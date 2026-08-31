/* ===========================================================================
 *  AI_RC — commandes physiques de la station sol (CDC EF-504)
 *
 *  « La station DOIT exposer des commandes physiques : armer, marquer,
 *    demander un resume. »
 *
 *  ---------------------------------------------------------------------------
 *  UN SEUL BOUTON, TROIS COMMANDES — ET UNE CONFIRMATION
 *  ---------------------------------------------------------------------------
 *  Le T3-S3 n'expose qu'un bouton utilisable de facon certaine (BOOT, GPIO0).
 *  Les commandes sont donc distinguees par la DUREE d'appui :
 *
 *     appui court   (< 800 ms)              -> MARQUE
 *     appui moyen   (800 ms .. 2500 ms)     -> demande de RESUME
 *     appui long    (>= 2500 ms)            -> PROPOSE un armement
 *
 *  ⚠️ ARMER NE PART JAMAIS SUR UN APPUI UNIQUE. L'appui long ne fait que
 *     PROPOSER : l'ecran pose la question, et un appui court dans les 5 s
 *     confirme. Un second appui long bascule la proposition ARMER/DESARMER.
 *     Sans confirmation, la proposition expire et rien n'est emis.
 *     Raison : armer met le vehicule en etat de declenchement ; une commande
 *     de cette nature ne doit pas pouvoir sortir d'un appui accidentel dans
 *     une poche ou d'un rebond de contact.
 *
 *  Si des boutons dedies sont cables (config_sol.h), leur appui court emet
 *  directement leur commande, et il annule une proposition en cours — deux
 *  interfaces qui se contredisent valent mieux qu'une action ambigue.
 *
 *  ---------------------------------------------------------------------------
 *  CE MODULE EST PUR
 *  ---------------------------------------------------------------------------
 *  Il ne lit aucune broche : on lui donne l'etat electrique et la date, il
 *  rend des commandes. Toute la logique d'anti-rebond, de classification et
 *  de confirmation se teste donc sur PC, en temps simule.
 *  ========================================================================= */

#ifndef AIRC_SOL_BOUTONS_H
#define AIRC_SOL_BOUTONS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AIRC_BTN_PRINCIPAL = 0,
    AIRC_BTN_MARQUE    = 1,
    AIRC_BTN_RESUME    = 2,
    AIRC_BTN_NB        = 3
} AircIdBouton;

typedef struct {
    bool     present;
    bool     lecture_precedente;
    bool     etat_stable;              /* true = enfonce, apres anti-rebond */
    uint64_t t_changement_us;          /* derniere transition ELECTRIQUE */
    uint64_t t_appui_us;               /* debut de l'appui stable en cours */
    bool     blocage_signale;
    bool     ignore_jusqu_relache;     /* bouton deja enfonce a l'initialisation */
} AircBouton;

/* Profondeur de la file de commandes produites en une scrutation. Trois
 * boutons peuvent relacher dans la meme fenetre de 10 ms ; une file de 4
 * garantit qu'aucune commande n'est perdue sans etre comptee. */
#define AIRC_CONSOLE_FILE  4u

typedef struct {
    AircBouton boutons[AIRC_BTN_NB];

    /* --- confirmation d'armement --- */
    bool     attente_confirmation;
    uint8_t  commande_proposee;        /* AircCommandeSol */
    uint64_t t_proposition_us;

    /* --- file de sortie --- */
    uint8_t  file[AIRC_CONSOLE_FILE];
    uint8_t  file_nb;

    /* --- diagnostic (CDC ENF-306) --- */
    uint32_t nb_blocages;              /* bouton enfonce plus longtemps que
                                          AIRC_SOL_BOUTON_BLOQUE_MS */
    uint32_t nb_propositions_expirees;
    uint32_t nb_commandes_produites;
    uint32_t nb_commandes_perdues;     /* file pleine : compte, jamais tu */
} AircConsole;

/* Initialise la console. `presents[]` dit quels boutons sont cables.
 * `appuyes[]` est l'etat electrique AU DEMARRAGE : un bouton deja enfonce
 * (BOOT maintenu au flash, contact colle) est ignore jusqu'a son relachement,
 * sinon la station emettrait une commande a chaque mise sous tension. */
void airc_console_init(AircConsole *c, const bool *presents,
                       const bool *appuyes, uint64_t t_us);

/* Scrute les boutons. `appuyes[]` a AIRC_BTN_NB entrees, true = enfonce.
 * A appeler periodiquement (AIRC_SOL_BOUTON_PERIODE_MS). */
void airc_console_scruter(AircConsole *c, const bool *appuyes, uint64_t t_us);

/* Retire la prochaine commande produite, ou AIRC_CMD_AUCUNE (0) si la file
 * est vide. A appeler en boucle apres chaque scrutation. */
uint8_t airc_console_retirer(AircConsole *c);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_BOUTONS_H */
