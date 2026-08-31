/* ===========================================================================
 *  AI_RC — banc de la machine a etats du vehicule, SANS CARTE
 *
 *  Pourquoi ce fichier existe : phase-0.md §3.1 D4. `ETAT_SOMMEIL` etait un
 *  cul-de-sac — aucune sortie logicielle, aucun sommeil profond arme. Le defaut
 *  a vecu parce que RIEN n'exercait la sequence
 *      STAND -> VEILLE -> (inactivite longue) -> ACTIVITE -> etat operationnel.
 *  Ce banc l'exerce, et refuse le retour du defaut.
 *
 *  `etats.cpp` ne touche aucun peripherique (etats.h §0, en-tete du module) : il
 *  se compile et se verifie sur PC. C'est precisement ce que ce fichier exploite.
 *
 *  Compilation et execution :
 *    g++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined \
 *        -I ../src ../src/etats.cpp test_etats.cpp -o /tmp/test_etats && /tmp/test_etats
 * ========================================================================= */

#include "etats.h"

#include <stdio.h>
#include <string.h>

static unsigned g_verifs = 0;
static unsigned g_echecs = 0;

static void verifier(bool condition, const char *libelle)
{
    g_verifs++;
    if (!condition) {
        g_echecs++;
        printf("  ECHEC : %s\n", libelle);
    }
}

static void verifier_etat(const Etats *e, EtatSysteme attendu, const char *libelle)
{
    g_verifs++;
    if (etats_courant(e) != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %s, obtenu %s\n",
               libelle, etats_nom(attendu), etats_nom(etats_courant(e)));
    }
}

#define US_PAR_S  1000000ull

/* Reglages nominaux : ceux de config/vehicule-A.cfg. */
static void reglages(EtatsReglages *r)
{
    etats_reglages_defaut(r);   /* veille 120 s, sommeil 900 s, annonce 500 ms */
}

/* Amene la machine en STAND, auto-test passe. */
static void amener_en_stand(Etats *e, uint64_t t)
{
    EtatsReglages r;
    reglages(&r);
    MotifReglageInvalide m = REGLAGE_OK;
    verifier(etats_init(e, &r, t, &m), "init sur reglages par defaut accepte");
    etats_autotest_termine(e, true, t);
    verifier_etat(e, ETAT_STAND, "BOOT -> STAND apres auto-test");
}

/* Fait avancer le temps par pas de 100 ms (cadence reelle de l'entretien) en
 * confirmant toute annonce d'endormissement demandee. Rend le nombre de
 * transitions observees. */
static unsigned avancer(Etats *e, uint64_t *t, uint64_t duree_us, bool confirmer_annonce)
{
    unsigned transitions = 0;
    const uint64_t pas = 100000ull;
    for (uint64_t ecoule = 0; ecoule < duree_us; ecoule += pas) {
        *t += pas;
        EtatSysteme cible = ETAT_BOOT;
        if (confirmer_annonce && etats_annonce_en_attente(e, &cible)) {
            etats_annonce_emise(e, *t);
        }
        EtatsTransition tr;
        memset(&tr, 0, sizeof tr);
        if (etats_maj(e, *t, &tr)) { transitions++; }
    }
    return transitions;
}

static void conditions_completes(ConditionsArmement *c)
{
    c->autotest_ok                   = true;
    c->terrain_charge                = true;
    c->position_dans_terrain         = true;
    c->config_crc_valide             = true;
    c->parametres_vehicule_complets  = true;
    c->sources_obligatoires_presentes= true;
    c->fix_gnss_suffisant            = true;
    c->stockage_pret                 = true;
}

/* ===========================================================================
 *  1. LA SEQUENCE QUI AURAIT REVELE D4
 * ========================================================================= */
static void t1_sequence_d4(void)
{
    printf("1. STAND -> VEILLE -> inactivite longue -> ACTIVITE -> operationnel\n");

    Etats e;
    uint64_t t = 1000000ull;
    amener_en_stand(&e, t);

    /* 130 s d'immobilite : STAND -> VEILLE (annonce EF-255 confirmee). */
    (void)avancer(&e, &t, 130 * US_PAR_S, true);
    verifier_etat(&e, ETAT_VEILLE, "immobile > 120 s : STAND -> VEILLE");

    /* 20 minutes de plus : l'ancienne version basculait ici en SOMMEIL, sans
     * retour possible. On exige desormais de rester en VEILLE. */
    (void)avancer(&e, &t, 1200 * US_PAR_S, true);
    verifier_etat(&e, ETAT_VEILLE,
                  "immobile > 900 s : reste en VEILLE, SOMMEIL n'est pas atteint");
    verifier(!e.annonce_en_attente,
             "aucune annonce d'endormissement profond n'est demandee");

    /* Le mouvement doit rendre la voiture operationnelle. */
    etats_signaler_activite(&e, t, ACTIVITE_MOUVEMENT);
    verifier_etat(&e, ETAT_STAND, "mouvement : VEILLE -> STAND");

    /* Et elle doit pouvoir s'armer immediatement. */
    ConditionsArmement c; conditions_completes(&c);
    MotifRefusArmement refus = REFUS_AUCUN;
    verifier(etats_armer(&e, t, &c, &refus), "armement accepte apres le reveil");
    verifier_etat(&e, ETAT_ARME, "STAND -> ARME");
}

/* ===========================================================================
 *  2. SOMMEIL N'EST PLUS UN CUL-DE-SAC, MEME SI ON L'Y FORCE
 *
 *  L'etat n'est plus atteignable par aucune transition ; ces trois cas forcent
 *  le champ a la main — c'est la seule facon de verifier qu'un etat retire ne
 *  se referme pas sur un vehicule qui y arriverait par un autre chemin.
 * ========================================================================= */
static void t2_sortie_garantie(void)
{
    printf("2. SOMMEIL force : trois sorties, toutes bornees\n");

    /* 2a — l'entretien periodique en sort seul, en un tour. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        e.etat = ETAT_SOMMEIL;
        t += 100000ull;
        EtatsTransition tr; memset(&tr, 0, sizeof tr);
        const bool a_bouge = etats_maj(&e, t, &tr);
        verifier(a_bouge, "etats_maj sort de SOMMEIL sans stimulus");
        verifier_etat(&e, ETAT_STAND, "SOMMEIL -> STAND par entretien");
        verifier(tr.motif == MOTIF_REVEIL_SOMMEIL,
                 "la transition porte le motif « reveil sur mouvement »");
        verifier(tr.depuis == ETAT_SOMMEIL, "la transition dit d'ou elle vient");
    }

    /* 2b — le mouvement en sort. C'est le scenario exact de D4 : le mouvement
     *      etait detecte et remonte, et ne declenchait rien. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        e.etat = ETAT_SOMMEIL;
        etats_signaler_activite(&e, t, ACTIVITE_MOUVEMENT);
        verifier_etat(&e, ETAT_STAND, "mouvement : SOMMEIL -> STAND");
    }

    /* 2c — la commande radio d'armement n'est plus refusee. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        e.etat = ETAT_SOMMEIL;
        ConditionsArmement c; conditions_completes(&c);
        MotifRefusArmement refus = REFUS_AUCUN;
        verifier(etats_armer(&e, t, &c, &refus),
                 "armement accepte depuis SOMMEIL (plus de REFUS_ETAT_INCOMPATIBLE)");
        verifier_etat(&e, ETAT_ARME, "SOMMEIL -> ARME");
    }
}

/* ===========================================================================
 *  3. CE QUI NE DOIT PAS AVOIR BOUGE
 * ========================================================================= */
static void t3_non_regression(void)
{
    printf("3. Non-regression du reste de la machine\n");

    /* 3a — EF-255 : l'annonce en deux temps gouverne toujours la VEILLE. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        (void)avancer(&e, &t, 130 * US_PAR_S, false);   /* on NE confirme PAS */
        EtatSysteme cible = ETAT_BOOT;
        const bool attente = etats_annonce_en_attente(&e, &cible);
        /* Le delai d'annonce (500 ms) est plus court que le pas de 100 ms x
         * plusieurs tours : la transition a donc pu se faire par expiration.
         * Ce qui est verifie ici, c'est qu'elle ne s'est pas faite EN SILENCE. */
        verifier(attente || e.nb_annonces_non_confirmees > 0u,
                 "EF-255 : endormissement soit annonce, soit compte comme non confirme");
        verifier(cible == ETAT_VEILLE || etats_courant(&e) == ETAT_VEILLE,
                 "EF-255 : la cible annoncee est la VEILLE");
    }

    /* 3b — une activite pendant l'attente d'annonce annule l'endormissement. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        t += 121 * US_PAR_S;
        EtatsTransition tr; memset(&tr, 0, sizeof tr);
        (void)etats_maj(&e, t, &tr);
        verifier(e.annonce_en_attente, "annonce demandee apres 121 s");
        etats_signaler_activite(&e, t, ACTIVITE_COMMANDE_SOL);
        verifier(!e.annonce_en_attente, "l'activite annule l'endormissement");
        verifier_etat(&e, ETAT_STAND, "et la machine reste en STAND");
    }

    /* 3c — EF-254 : aucune economie en ARME ni en RUN, et pas de temporisation
     *      d'inactivite qui les ferait basculer. */
    {
        Etats e; uint64_t t = 1000000ull;
        amener_en_stand(&e, t);
        ConditionsArmement c; conditions_completes(&c);
        MotifRefusArmement refus = REFUS_AUCUN;
        verifier(etats_armer(&e, t, &c, &refus), "armement depuis STAND");
        (void)avancer(&e, &t, 1200 * US_PAR_S, true);
        verifier_etat(&e, ETAT_ARME, "ARME ne s'endort jamais, meme immobile 20 min");
        verifier(etats_cadence_imu_hz(&e) == e.reglages.cadence_imu_pleine_hz,
                 "EF-254 : cadence IMU pleine en ARME");
        verifier(!etats_sommeil_autorise(&e), "EF-254 : aucun sommeil autorise en ARME");

        verifier(etats_debut_run(&e, t), "ARME -> RUN");
        (void)avancer(&e, &t, 1200 * US_PAR_S, true);
        verifier_etat(&e, ETAT_RUN, "RUN ne s'endort jamais");
        verifier(etats_fin_run(&e, t), "RUN -> REFROIDISSEMENT");
        verifier_etat(&e, ETAT_REFROIDISSEMENT, "fin de run");
        (void)avancer(&e, &t, 130 * US_PAR_S, true);
        verifier_etat(&e, ETAT_STAND, "REFROIDISSEMENT -> STAND apres 120 s");
    }

    /* 3d — les etats d'ou l'on ne s'arme pas restent fermes. */
    {
        Etats e; uint64_t t = 1000000ull;
        EtatsReglages r; reglages(&r);
        MotifReglageInvalide m = REGLAGE_OK;
        (void)etats_init(&e, &r, t, &m);          /* BOOT, auto-test non passe */
        ConditionsArmement c; conditions_completes(&c);
        MotifRefusArmement refus = REFUS_AUCUN;
        verifier(!etats_armer(&e, t, &c, &refus), "armement refuse depuis BOOT");
        verifier(refus == REFUS_ETAT_INCOMPATIBLE, "et le motif est l'etat");

        amener_en_stand(&e, t);
        (void)etats_armer(&e, t, &c, &refus);
        (void)etats_debut_run(&e, t);
        verifier_etat(&e, ETAT_RUN, "en RUN");
        verifier(!etats_armer(&e, t, &c, &refus), "armement refuse depuis RUN");
        verifier(refus == REFUS_ETAT_INCOMPATIBLE, "et le motif est l'etat");
    }

    /* 3e — la politique de chaque etat reste celle de la table. */
    {
        verifier(etats_politique(ETAT_STAND)->wifi_bt_autorises,
                 "ENF-404 : WiFi/BT autorises en STAND");
        verifier(!etats_politique(ETAT_VEILLE)->wifi_bt_autorises,
                 "ENF-404 : WiFi/BT interdits en VEILLE");
        verifier(!etats_politique(ETAT_VEILLE)->oled_allume,
                 "EF-258 : OLED eteint en VEILLE");
        verifier(etats_politique(ETAT_VEILLE)->mode_gnss == GNSS_ECONOMIE,
                 "EF-252 : la VEILLE conserve le fix");
    }

    /* 3f — la valeur 3 du format reste celle de SOMMEIL (CDC EX-02). */
    {
        verifier((int)ETAT_SOMMEIL == 3, "EX-02 : ETAT_SOMMEIL vaut toujours 3");
        verifier(strcmp(etats_nom(ETAT_SOMMEIL), "SOMMEIL") == 0,
                 "EX-02 : le nom de l'etat 3 est inchange");
        verifier((int)ETAT_NB == 7, "EX-02 : le nombre d'etats est inchange");
    }
}

int main(void)
{
    printf("=== Banc de la machine a etats du vehicule (D4) ===\n");
    t1_sequence_d4();
    t2_sortie_garantie();
    t3_non_regression();
    printf("=== %u verifications, %u echec(s) ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
