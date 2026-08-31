/* ===========================================================================
 *  AI_RC — commandes physiques : implementation
 *
 *  Aucune lecture de broche ici : voir boutons.h.
 *  ========================================================================= */

#include "boutons.h"

#include <string.h>

#include "commande_sol.h"
#include "config_sol.h"

/* Duree ecoulee en millisecondes, saturee. */
static uint32_t ecoule_ms(uint64_t t_us, uint64_t t_ref_us)
{
    if (t_us <= t_ref_us) { return 0; }
    const uint64_t d = (t_us - t_ref_us) / 1000u;
    return (d > 0xFFFFFFFFull) ? 0xFFFFFFFFu : (uint32_t)d;
}

static void empiler(AircConsole *c, uint8_t commande)
{
    if (!airc_cmd_valide(commande)) { return; }
    if (c->file_nb >= AIRC_CONSOLE_FILE) {
        /* Ne peut arriver que si l'appelant ne vide pas la file. Compte
           plutot que d'ecraser : une commande perdue en silence serait une
           commande que l'operateur croit avoir donnee. */
        c->nb_commandes_perdues++;
        return;
    }
    c->file[c->file_nb++] = commande;
    c->nb_commandes_produites++;
}

static void annuler_proposition(AircConsole *c)
{
    c->attente_confirmation = false;
    c->commande_proposee    = (uint8_t)AIRC_CMD_AUCUNE;
    c->t_proposition_us     = 0u;
}

void airc_console_init(AircConsole *c, const bool *presents,
                       const bool *appuyes, uint64_t t_us)
{
    if (c == NULL) { return; }
    memset(c, 0, sizeof *c);
    c->commande_proposee = (uint8_t)AIRC_CMD_AUCUNE;

    for (unsigned i = 0; i < (unsigned)AIRC_BTN_NB; ++i) {
        AircBouton *b = &c->boutons[i];
        b->present              = (presents != NULL) ? presents[i] : false;
        const bool appuye       = (appuyes != NULL) ? appuyes[i] : false;
        b->lecture_precedente   = appuye;
        b->etat_stable          = appuye;
        b->t_changement_us      = t_us;
        b->t_appui_us           = t_us;
        b->ignore_jusqu_relache = appuye;
    }
}

/* Traduit une duree d'appui du bouton principal en action. */
static void action_bouton_principal(AircConsole *c, uint32_t duree_ms,
                                    uint64_t t_us)
{
    if (c->attente_confirmation) {
        if (duree_ms < AIRC_SOL_BOUTON_COURT_MAX_MS) {
            /* Confirmation explicite. */
            empiler(c, c->commande_proposee);
            annuler_proposition(c);
            return;
        }
        if (duree_ms >= AIRC_SOL_BOUTON_MOYEN_MAX_MS) {
            /* Second appui long : bascule ARMER <-> DESARMER, et la fenetre
               de confirmation redemarre — sinon la question changerait sous
               les doigts de l'operateur juste avant d'expirer. */
            c->commande_proposee = (c->commande_proposee == (uint8_t)AIRC_CMD_ARMER)
                                 ? (uint8_t)AIRC_CMD_DESARMER
                                 : (uint8_t)AIRC_CMD_ARMER;
            c->t_proposition_us = t_us;
            return;
        }
        /* Appui moyen pendant une proposition : ni oui ni non. On annule,
           parce qu'une proposition ambigue ne doit pas rester a l'ecran. */
        annuler_proposition(c);
        return;
    }

    if (duree_ms < AIRC_SOL_BOUTON_COURT_MAX_MS) {
        empiler(c, (uint8_t)AIRC_CMD_MARQUE);
    } else if (duree_ms < AIRC_SOL_BOUTON_MOYEN_MAX_MS) {
        empiler(c, (uint8_t)AIRC_CMD_RESUME);
    } else {
        c->attente_confirmation = true;
        c->commande_proposee    = (uint8_t)AIRC_CMD_ARMER;
        c->t_proposition_us     = t_us;
    }
}

void airc_console_scruter(AircConsole *c, const bool *appuyes, uint64_t t_us)
{
    if (c == NULL || appuyes == NULL) { return; }

    /* --- expiration d'une proposition non confirmee ---------------------- */
    if (c->attente_confirmation
        && ecoule_ms(t_us, c->t_proposition_us) > AIRC_SOL_CONFIRMATION_MS) {
        annuler_proposition(c);
        c->nb_propositions_expirees++;
    }

    for (unsigned i = 0; i < (unsigned)AIRC_BTN_NB; ++i) {
        AircBouton *b = &c->boutons[i];
        if (!b->present) { continue; }

        const bool brut = appuyes[i];

        /* --- anti-rebond : toute transition electrique redemarre le compte -- */
        if (brut != b->lecture_precedente) {
            b->lecture_precedente = brut;
            b->t_changement_us    = t_us;
        }
        const bool stable =
            ecoule_ms(t_us, b->t_changement_us) >= AIRC_SOL_BOUTON_ANTIREBOND_MS;

        /* --- front confirme ---------------------------------------------- */
        if (stable && (brut != b->etat_stable)) {
            b->etat_stable = brut;

            if (brut) {
                b->t_appui_us      = t_us;
                b->blocage_signale = false;
                continue;
            }

            const uint32_t duree_ms = ecoule_ms(t_us, b->t_appui_us);

            if (b->ignore_jusqu_relache) {
                /* Bouton deja enfonce a l'initialisation (BOOT maintenu au
                   flash, contact colle) : ce relachement ne vaut pas commande. */
                b->ignore_jusqu_relache = false;
                continue;
            }
            if (b->blocage_signale) {
                continue;   /* appui anormal deja signale : aucune commande */
            }

            switch ((AircIdBouton)i) {
                case AIRC_BTN_PRINCIPAL:
                    action_bouton_principal(c, duree_ms, t_us);
                    break;
                case AIRC_BTN_MARQUE:
                case AIRC_BTN_RESUME:
                    /* Un bouton dedie annule une proposition en cours : deux
                       interfaces qui se contredisent valent mieux qu'une
                       action ambigue. */
                    annuler_proposition(c);
                    empiler(c, (i == (unsigned)AIRC_BTN_MARQUE)
                                   ? (uint8_t)AIRC_CMD_MARQUE
                                   : (uint8_t)AIRC_CMD_RESUME);
                    break;
                default:
                    break;
            }
            continue;
        }

        /* --- appui maintenu : detection de blocage ------------------------ */
        if (b->etat_stable && !b->blocage_signale
            && ecoule_ms(t_us, b->t_appui_us) > AIRC_SOL_BOUTON_BLOQUE_MS) {
            b->blocage_signale = true;
            c->nb_blocages++;
            /* Un bouton bloque ne doit surtout pas pouvoir confirmer un
               armement : la proposition en cours tombe. */
            annuler_proposition(c);
        }
    }
}

uint8_t airc_console_retirer(AircConsole *c)
{
    if (c == NULL || c->file_nb == 0u) { return (uint8_t)AIRC_CMD_AUCUNE; }
    const uint8_t cmd = c->file[0];
    for (unsigned i = 1; i < c->file_nb; ++i) {
        c->file[i - 1u] = c->file[i];
    }
    c->file_nb--;
    return cmd;
}
