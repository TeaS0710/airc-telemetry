/* ===========================================================================
 *  AI_RC — machine a etats et gestion d'energie du vehicule (implementation)
 *
 *  Voir etats.h pour le contrat. Ce fichier ne touche a aucun peripherique :
 *  il decide, il ne fait pas. C'est ce qui le rend testable sans carte.
 *
 *  C++17 restreint : ni exception, ni RTTI, ni allocation, ni conteneur STL,
 *  ni flottant. Tous les tableaux sont de taille fixe et connue a la
 *  compilation (CDC ENF-101).
 *  ========================================================================= */

#include "etats.h"

#include <string.h>

/* ===========================================================================
 *  1. LA TABLE DES POLITIQUES — et sa verification a la compilation
 *
 *  Trois exigences du CDC sont des proprietes de cette table. On ne les confie
 *  pas a la relecture : `static_assert` les impose. Si quelqu'un met un jour
 *  une economie d'energie en ARME « juste pour tester », le firmware ne
 *  compile plus. C'est la seule forme de garantie qui survit au temps.
 * ========================================================================= */

static constexpr PolitiqueEnergie POLITIQUES[ETAT_NB] = {
    /* ETAT_BOOT — auto-test.
     *
     * ⚠️ ECART ASSUME SUR EF-258 (« OLED eteint hors STAND »), a arbitrer :
     *    l'OLED est ALLUME en BOOT. Justification : EF-258 est motive par la
     *    consommation (15 mA), or BOOT dure <= 10 s (ENF-107) — soit 0,04 mAh,
     *    negligeable devant les 3000 mAh du pack. Et usage.md §3.1 exige que
     *    le resultat de l'auto-test soit lisible sur l'OLED : en cas d'echec,
     *    c'est le SEUL canal disponible, puisque ni la radio ni le WiFi ne
     *    sont encore surs. Un auto-test qui echoue en silence coute un run.
     *    Si cet ecart est refuse, passer `oled_allume` a false ici et adapter
     *    l'assertion `politiques_coherentes`. */
    { CADENCE_REDUITE,          GNSS_PLEIN,    RADIO_ARRET,  true,  false, false, false, false },

    /* ETAT_STAND — le seul etat ou le 2,4 GHz est autorise (ENF-404, EF-209).
     * IMU a cadence reduite : rien n'est enregistre, seul le mouvement compte. */
    { CADENCE_REDUITE,          GNSS_PLEIN,    RADIO_ECOUTE, true,  true,  false, false, false },

    /* ETAT_VEILLE — EF-251, EF-252.
     * ⚠️ GNSS_ECONOMIE et non GNSS_BACKUP : le fix est CONSERVE. C'est toute
     * la difference entre un reveil a 20 ms et un reveil a 5 s, donc entre un
     * run exploitable et la moitie d'un run. */
    { CADENCE_REDUITE,          GNSS_ECONOMIE, RADIO_BALISE, false, false, false, true,  false },

    /* ETAT_SOMMEIL — EF-253. Seule l'interruption de mouvement du QMI8658
     * reste vivante. Le reveil redemarre la puce : voir etats_init_reveil_sommeil.
     * ⚠️ ETAT NON ATTEIGNABLE dans cette version (etats.h §0). Cette ligne
     * decrit la politique CIBLE et n'est appliquee par personne : elle reste ici
     * pour que la reintroduction de l'etat n'ait pas a la reinventer, et parce
     * que la table est indexee par la valeur de l'enumeration. */
    { CADENCE_REVEIL_MOUVEMENT, GNSS_BACKUP,   RADIO_ARRET,  false, false, false, false, true  },

    /* ETAT_ARME — ⚠️ CDC EF-254 : AUCUNE economie. Pleine cadence partout,
     * aucun sommeil autorise. Le pre-declenchement tourne. */
    { CADENCE_PLEINE,           GNSS_PLEIN,    RADIO_RUN,    false, false, true,  false, false },

    /* ETAT_RUN — idem, plus le log. Aucune allocation, aucun blocage. */
    { CADENCE_PLEINE,           GNSS_PLEIN,    RADIO_RUN,    false, false, true,  false, false },

    /* ETAT_REFROIDISSEMENT — EF-211. Cadence reduite : le run est fini, seule
     * la derive lente (thermique en phase B) interesse encore. */
    { CADENCE_REDUITE,          GNSS_PLEIN,    RADIO_RUN,    false, false, true,  false, false }
};

/* --- Les trois exigences, verifiees a la compilation ---------------------- */
static constexpr bool politiques_coherentes()
{
    for (unsigned i = 0; i < (unsigned)ETAT_NB; ++i) {
        const PolitiqueEnergie &p = POLITIQUES[i];

        /* CDC EF-254 — aucune economie d'energie en ARME ni en RUN. */
        if (i == (unsigned)ETAT_ARME || i == (unsigned)ETAT_RUN) {
            if (p.classe_cadence_imu != CADENCE_PLEINE) return false;
            if (p.mode_gnss          != GNSS_PLEIN)     return false;
            if (p.veille_legere_autorisee)              return false;
            if (p.veille_profonde_autorisee)            return false;
        }

        /* CDC ENF-404 et EF-209 — WiFi et Bluetooth en STAND uniquement. */
        if (p.wifi_bt_autorises && i != (unsigned)ETAT_STAND) return false;

        /* CDC EF-258 — OLED hors STAND, seule exception documentee : BOOT. */
        if (p.oled_allume && i != (unsigned)ETAT_STAND && i != (unsigned)ETAT_BOOT) {
            return false;
        }

        /* CDC EF-252 — la VEILLE conserve le fix. */
        if (i == (unsigned)ETAT_VEILLE && p.mode_gnss != GNSS_ECONOMIE) return false;

        /* CDC EF-253 — le SOMMEIL ne se reveille que sur mouvement. */
        if (i == (unsigned)ETAT_SOMMEIL) {
            if (p.classe_cadence_imu != CADENCE_REVEIL_MOUVEMENT) return false;
            if (!p.veille_profonde_autorisee)                     return false;
        }

        /* Un etat qui autorise le sommeil ne peut pas journaliser. */
        if ((p.veille_legere_autorisee || p.veille_profonde_autorisee) && p.log_actif) {
            return false;
        }
    }
    return true;
}

static_assert(politiques_coherentes(),
              "Table des politiques d'energie incoherente avec le CDC "
              "(EF-252, EF-253, EF-254, EF-258, ENF-404)");

const PolitiqueEnergie *etats_politique(EtatSysteme etat)
{
    if ((unsigned)etat >= (unsigned)ETAT_NB) {
        /* Un etat hors domaine ne rend pas NULL — l'appelant deferencerait.
         * Il rend la politique la plus prudente : celle de BOOT. */
        return &POLITIQUES[ETAT_BOOT];
    }
    return &POLITIQUES[etat];
}

/* ===========================================================================
 *  2. NOMS — pour l'OLED, la console et le journal
 * ========================================================================= */

const char *etats_nom(EtatSysteme etat)
{
    switch (etat) {
    case ETAT_BOOT:            return "BOOT";
    case ETAT_STAND:           return "STAND";
    case ETAT_VEILLE:          return "VEILLE";
    case ETAT_SOMMEIL:         return "SOMMEIL";
    case ETAT_ARME:            return "ARME";
    case ETAT_RUN:             return "RUN";
    case ETAT_REFROIDISSEMENT: return "REFROIDISSEMENT";
    case ETAT_NB:              break;
    }
    return "INCONNU";
}

const char *etats_nom_motif(MotifTransition motif)
{
    switch (motif) {
    case MOTIF_INITIALISATION:       return "initialisation";
    case MOTIF_AUTOTEST_OK:          return "auto-test reussi";
    case MOTIF_AUTOTEST_ECHOUE:      return "auto-test echoue";
    case MOTIF_INACTIVITE:           return "inactivite";
    case MOTIF_INACTIVITE_LONGUE:    return "inactivite longue";
    case MOTIF_ACTIVITE:             return "activite";
    case MOTIF_ARMEMENT:             return "armement";
    case MOTIF_DESARMEMENT:          return "desarmement";
    case MOTIF_DEBUT_RUN:            return "debut de run";
    case MOTIF_FIN_RUN:              return "fin de run";
    case MOTIF_REFROIDISSEMENT_FINI: return "refroidissement termine";
    case MOTIF_REVEIL_SOMMEIL:       return "reveil sur mouvement";
    case MOTIF_ENERGIE_CRITIQUE:     return "energie critique";
    }
    return "inconnu";
}

const char *etats_nom_refus(MotifRefusArmement motif)
{
    switch (motif) {
    case REFUS_AUCUN:                 return "aucun";
    case REFUS_ETAT_INCOMPATIBLE:     return "etat incompatible";
    case REFUS_REGLAGES_INVALIDES:    return "reglages invalides";
    case REFUS_AUTOTEST:              return "auto-test non passe";
    case REFUS_TERRAIN_ABSENT:        return "aucun terrain charge";
    case REFUS_HORS_TERRAIN:          return "position hors du terrain declare";
    case REFUS_CONFIG_INVALIDE:       return "CRC de configuration faux";
    case REFUS_PARAMETRES_INCOMPLETS: return "parametres vehicule incomplets";
    case REFUS_SOURCES_ABSENTES:      return "source obligatoire absente";
    case REFUS_FIX_INSUFFISANT:       return "fix GNSS insuffisant";
    case REFUS_STOCKAGE:              return "stockage indisponible";
    case REFUS_ENERGIE_CRITIQUE:      return "energie critique";
    }
    return "inconnu";
}

const char *etats_nom_motif_reglage(MotifReglageInvalide motif)
{
    switch (motif) {
    case REGLAGE_OK:                 return "aucun";
    case REGLAGE_TEMPORISATIONS:     return "temporisations veille/sommeil incoherentes";
    case REGLAGE_CADENCE_NULLE:      return "cadence nulle";
    case REGLAGE_CAPACITE_NULLE:     return "capacite batterie nulle";
    case REGLAGE_OCV_NON_CROISSANTE: return "courbe OCV non croissante";
    case REGLAGE_FRACTION_ABSURDE:   return "fraction exploitable hors domaine";
    case REGLAGE_SEUIL_AUTONOMIE:    return "seuil d'autonomie hors domaine";
    }
    return "inconnu";
}

/* ⚠️ FORME COURTE, POUR L'ECRAN — ajoutee le 1er septembre 2026.
 *
 * `etats_nom_motif_energie` rend des phrases : « consommation moyenne nulle »,
 * 25 caracteres. L'ecran de bord compose « bat %umV ?%s » sur 25 COLONNES, dont
 * douze sont deja prises par « bat 2221mV ? ». Le motif etait donc coupe a
 * treize caracteres et s'affichait « bat 2221mV ?consommation> » — le « > »
 * etant la marque de troncature d'`ecran_champ`.
 *
 * ⚠️ La marque a fait son travail : elle a rendu la coupure VISIBLE au lieu de
 * la taire. Ce qui manquait, c'etait un texte taille pour la place disponible.
 * On ne raccourcit pas les phrases longues — elles servent au journal et au
 * rapport, ou la place ne manque pas — on ajoute une forme courte pour le seul
 * consommateur qui est a l'etroit.
 *
 * Contrainte : 13 caracteres au maximum, marge zero. Toute nouvelle valeur doit
 * la respecter, et `test_ecran_bord.cpp` la garde. */
const char *etats_code_motif_energie(MotifEnergie motif)
{
    switch (motif) {
    case ENERGIE_VALIDE:              return "valide";        /*  6 */
    case ENERGIE_SOURCE_ABSENTE:      return "pmu muet";      /*  8 */
    case ENERGIE_SOC_INITIAL_INCONNU: return "soc initial?";  /* 12 */
    case ENERGIE_EN_CHARGE:           return "en charge";     /*  9 */
    case ENERGIE_CONSOMMATION_NULLE:  return "conso nulle";   /* 11 */
    case ENERGIE_CAPACITE_INCONNUE:   return "capacite?";     /*  9 */
    }
    return "inconnu";
}

const char *etats_nom_motif_energie(MotifEnergie motif)
{
    switch (motif) {
    case ENERGIE_VALIDE:              return "valide";
    case ENERGIE_SOURCE_ABSENTE:      return "AXP2101 muet";
    case ENERGIE_SOC_INITIAL_INCONNU: return "etat de charge initial inconnu";
    case ENERGIE_EN_CHARGE:           return "batterie en charge";
    case ENERGIE_CONSOMMATION_NULLE:  return "consommation moyenne nulle";
    case ENERGIE_CAPACITE_INCONNUE:   return "capacite non configuree";
    }
    return "inconnu";
}

/* ===========================================================================
 *  3. REGLAGES
 * ========================================================================= */

void etats_reglages_defaut(EtatsReglages *r)
{
    if (r == NULL) return;
    memset(r, 0, sizeof(*r));

    /* config/vehicule-A.cfg [energie] veille_apres_s = 120 */
    r->veille_apres_us  = (uint64_t)120 * 1000000u;
    /* config/vehicule-A.cfg [energie] sommeil_apres_s = 900 */
    r->sommeil_apres_us = (uint64_t)900 * 1000000u;
    /* CDC EF-211 : 120 s de journalisation apres la ligne. Sans consequence en
     * phase A (aucun capteur thermique), mais l'etat existe deja et sa duree
     * est configuree une fois pour toutes. */
    r->refroidissement_us = (uint64_t)120 * 1000000u;

    /* CDC EF-255 — delai laisse a l'annonce d'endormissement.
     * Calcul : une trame d'evenement part hors cadence et arrive en ~30 ms
     * (decoupage.md §4.2). 500 ms laissent donc une quinzaine d'occasions,
     * ce qui couvre une rafale de pertes, sans jamais bloquer l'endormissement
     * si la radio est reellement morte. */
    r->annonce_timeout_us = 500000u;

    /* config/vehicule-A.cfg [acquisition] — cadences REELLES, relues (EF-101c) */
    r->cadence_imu_pleine_hz    = 4000u;
    /* baseline.md §1.4 : 100 Hz en STAND et en VEILLE, « pre-declenchement
     * grossier ». Suffisant pour detecter un mouvement, 40x moins couteux.
     * ⚠️ INERTE dans cette version (phase-0.md §3.2 D10, baseline.md §1.2 bis c) :
     * `etats_cadence_imu_hz()` rend bien cette valeur, mais PERSONNE NE L'APPELLE.
     * L'ODR du QMI8658 est fixe une fois au demarrage et jamais reconfigure : la
     * centrale tourne a 4 kHz en STAND comme en VEILLE. Le reglage reste ici pour
     * que le jour ou la reconfiguration est ecrite, il n'y ait rien a reinventer.
     * Ce n'est pas une valeur fausse : c'est une valeur JUSTE et NON APPLIQUEE,
     * et baseline.md §1.4 le dit colonne par colonne. */
    r->cadence_imu_reduite_hz   = 100u;
    r->cadence_gnss_pleine_hz   = 10u;
    /* baseline.md §1.4 : 1 Hz en power-save, fix conserve.
     * ⚠️ INERTE pour la meme raison, et pour une seconde : le pilote `GnssUbx`
     * n'expose AUCUNE commande d'economie d'energie (ni UBX-CFG-PM2, ni CFG-PMS).
     * Meme appelee, cette valeur n'aurait pas ou aller. */
    r->cadence_gnss_economie_hz = 1u;

    r->oled_eteint_au_stand = false;

    /* baseline.md §1.1 : 18650 de 3500 mAh, dont 3000 reellement exploitables
     * (tension de coupure, rendement du convertisseur, froid).
     * fraction = 3000 / 3500 = 0,857 -> 857 pour mille. */
    r->capacite_batterie_mah       = 3500u;
    r->fraction_exploitable_pmille = 857u;

    /* Courbe tension a vide -> etat de charge d'un element Li-ion 18650, par
     * pas de 10 %. ⚠️ ORDRE DE GRANDEUR de fiche technique, destine a etre
     * remplace par la mesure : la carte enregistre sa propre consommation
     * (CDC EF-256, baseline.md §1.6). C'est un REGLAGE, pas une constante du
     * code, precisement pour qu'il se corrige sans reflash (CDC EX-11). */
    static const uint16_t OCV_DEFAUT[ETATS_OCV_NB_POINTS] = {
        3000u, 3450u, 3570u, 3650u, 3720u, 3780u, 3850u, 3930u, 4020u, 4110u, 4180u
    };
    for (unsigned i = 0; i < ETATS_OCV_NB_POINTS; ++i) {
        r->tension_ocv_mv[i] = OCV_DEFAUT[i];
    }

    /* Au-dela de ce courant, la chute ohmique interne fausse la lecture de la
     * tension a vide. C'est un critere PHYSIQUE : a 30 mA sur un 18650 de
     * ~50 mOhm la chute est de ~1,5 mV, soit ~0,25 % d'etat de charge sur la
     * courbe ci-dessus. Il ne se regle pas sur l'etat du logiciel.
     *
     * ⚠️ CONSEQUENCE MESUREE DE D10 (phase-0.md §3.2, baseline.md §1.6) :
     * la justification d'origine de ce seuil etait « 30 mA laisse passer la
     * VEILLE (~10 mA) et le SOMMEIL (~0,25 mA) ». CES DEUX ETATS N'EXISTENT PAS
     * A CES COURANTS. Le SOMMEIL est retire (etats.h §0) et la VEILLE consomme
     * ~88 mA parce que la politique d'energie n'est appliquee qu'en partie.
     * Le seuil n'est donc franchi dans AUCUN etat atteignable, et
     * `resistance_interne_mohm` vaut 0 : l'etat de charge initial reste
     * INCONNU en permanence, et EF-256/EF-257 ne publient aucun pourcentage.
     *
     * ⚠️ NE PAS « corriger » cela en montant le seuil a 100 mA. Ce serait
     * rendre un pourcentage plausible et faux — le defaut meme que ce projet
     * combat. Les trois issues legitimes sont dans baseline.md §1.6. */
    r->courant_repos_max_ma = 30u;

    /* 0 = resistance interne inconnue. Tant qu'elle vaut 0, aucune correction
     * de la tension a vide n'est possible sous charge : l'etat de charge
     * initial reste INCONNU plutot qu'estime a la louche. */
    r->resistance_interne_mohm = 0u;

    /* CDC ENF-308 — vidange d'urgence du tampon. 3,2 V par element : au-dela
     * la courbe de decharge plonge, et le convertisseur decroche peu apres. */
    r->tension_critique_mv = 3200u;

    /* config/vehicule-A.cfg [energie] seuil_autonomie_pct = 20 */
    r->seuil_autonomie_pct = 20u;
}

bool etats_reglages_verifier(const EtatsReglages *r, MotifReglageInvalide *motif)
{
    MotifReglageInvalide m = REGLAGE_OK;

    if (r == NULL) {
        m = REGLAGE_TEMPORISATIONS;
    } else if (r->veille_apres_us == 0u || r->sommeil_apres_us == 0u ||
               r->sommeil_apres_us <= r->veille_apres_us ||
               r->annonce_timeout_us == 0u) {
        /* Un sommeil plus court que la veille court-circuiterait la VEILLE,
         * donc perdrait le fix GNSS a chaque arret de deux minutes. */
        m = REGLAGE_TEMPORISATIONS;
    } else if (r->cadence_imu_pleine_hz == 0u || r->cadence_imu_reduite_hz == 0u ||
               r->cadence_gnss_pleine_hz == 0u || r->cadence_gnss_economie_hz == 0u) {
        m = REGLAGE_CADENCE_NULLE;
    } else if (r->capacite_batterie_mah == 0u) {
        m = REGLAGE_CAPACITE_NULLE;
    } else if (r->fraction_exploitable_pmille == 0u ||
               r->fraction_exploitable_pmille > 1000u) {
        m = REGLAGE_FRACTION_ABSURDE;
    } else if (r->seuil_autonomie_pct > 100u) {
        m = REGLAGE_SEUIL_AUTONOMIE;
    } else {
        for (unsigned i = 1; i < ETATS_OCV_NB_POINTS; ++i) {
            if (r->tension_ocv_mv[i] <= r->tension_ocv_mv[i - 1u]) {
                /* Une courbe non strictement croissante rendrait l'inversion
                 * OCV -> etat de charge ambigue : deux charges pour une meme
                 * tension. On refuse, on ne devine pas. */
                m = REGLAGE_OCV_NON_CROISSANTE;
                break;
            }
        }
    }

    if (motif != NULL) *motif = m;
    return (m == REGLAGE_OK);
}

/* ===========================================================================
 *  4. OUTILS INTERNES
 * ========================================================================= */

/* Incremente sans jamais deborder : un compteur qui repasse a zero ment
 * (robustesse.md §6). */
static void incrementer_saturant(uint32_t *compteur)
{
    if (*compteur < 0xFFFFFFFFu) (*compteur)++;
}

static void transitionner(Etats *e, EtatSysteme vers, MotifTransition motif,
                          uint64_t maintenant_us, EtatsTransition *sortie)
{
    if (sortie != NULL) {
        sortie->horodatage_us = maintenant_us;
        sortie->depuis        = e->etat;
        sortie->vers          = vers;
        sortie->motif         = motif;
    }
    e->etat             = vers;
    e->t_entree_etat_us = maintenant_us;
    incrementer_saturant(&e->nb_transitions);
}

/* Duree ecoulee, protegee contre un horodatage qui recule.
 * Le compteur monotone en microsecondes ne recule pas (CDC ENF-106), mais un
 * appelant peut se tromper : on rend 0 plutot qu'une duree de 584 000 ans. */
static uint64_t ecoule_us(uint64_t maintenant_us, uint64_t depuis_us)
{
    return (maintenant_us >= depuis_us) ? (maintenant_us - depuis_us) : 0u;
}

/* ===========================================================================
 *  5. CYCLE DE VIE
 * ========================================================================= */

static bool initialiser(Etats *e, const EtatsReglages *reglages,
                        uint64_t maintenant_us, MotifReglageInvalide *motif,
                        bool reveil_sommeil)
{
    if (e == NULL) return false;
    memset(e, 0, sizeof(*e));

    MotifReglageInvalide m = REGLAGE_OK;
    const bool ok = etats_reglages_verifier(reglages, &m);
    if (motif != NULL) *motif = m;

    if (ok) {
        e->reglages = *reglages;
    } else {
        /* ⚠️ Aucun repli silencieux sur des valeurs par defaut ici : la
         * machine reste en BOOT et n'armera jamais. Le repli sur defauts est
         * une decision de l'appelant (CDC ENF-307), qui doit l'annoncer. */
        etats_reglages_defaut(&e->reglages);
    }
    e->reglages_valides = ok;

    e->etat                    = reveil_sommeil ? ETAT_STAND : ETAT_BOOT;
    e->t_entree_etat_us        = maintenant_us;
    e->t_derniere_activite_us  = maintenant_us;
    e->t_maintenant_us         = maintenant_us;
    e->autotest_ok             = false;
    e->fix_a_reconstruire      = reveil_sommeil;

    e->energie.valide = false;
    e->energie.motif  = (uint8_t)ENERGIE_SOURCE_ABSENTE;
    e->dernier_refus  = REFUS_AUCUN;

    return ok;
}

bool etats_init(Etats *e, const EtatsReglages *reglages, uint64_t maintenant_us,
                MotifReglageInvalide *motif)
{
    return initialiser(e, reglages, maintenant_us, motif, false);
}

bool etats_init_reveil_sommeil(Etats *e, const EtatsReglages *reglages,
                               uint64_t maintenant_us, MotifReglageInvalide *motif)
{
    const bool ok = initialiser(e, reglages, maintenant_us, motif, true);
    if (e != NULL) {
        /* Le reveil de SOMMEIL suppose que l'auto-test materiel a deja reussi
         * lors du demarrage precedent — la carte n'a pas ete debranchee, elle
         * a dormi. L'application peut le refaire et corriger par
         * `etats_autotest_termine`. */
        e->autotest_ok = true;
    }
    return ok;
}

void etats_autotest_termine(Etats *e, bool ok, uint64_t maintenant_us)
{
    if (e == NULL) return;
    e->t_maintenant_us = maintenant_us;
    e->autotest_ok     = ok;
    if (ok && e->etat == ETAT_BOOT && e->reglages_valides) {
        transitionner(e, ETAT_STAND, MOTIF_AUTOTEST_OK, maintenant_us, NULL);
        e->t_derniere_activite_us = maintenant_us;
    }
    /* Si l'auto-test echoue, on RESTE en BOOT. L'OLED reste allume, l'operateur
     * voit le defaut. Un defaut silencieux au stand coute un run entier
     * (usage.md §3.1). */
}

/* ===========================================================================
 *  6. ENTRETIEN PERIODIQUE
 * ========================================================================= */

/* Demande l'annonce d'endormissement. Ne transitionne pas encore : c'est tout
 * l'objet de EF-255. */
static void demander_annonce(Etats *e, EtatSysteme cible, uint64_t maintenant_us)
{
    e->annonce_en_attente   = true;
    e->annonce_confirmee    = false;
    e->annonce_cible        = cible;
    e->t_demande_annonce_us = maintenant_us;
}

bool etats_maj(Etats *e, uint64_t maintenant_us, EtatsTransition *transition)
{
    if (e == NULL) return false;
    e->t_maintenant_us = maintenant_us;

    if (!e->reglages_valides) return false;   /* bloque en BOOT, deja annonce */

    /* --- 1. Endormissement en attente d'annonce — CDC EF-255 -------------- */
    if (e->annonce_en_attente) {
        const bool expire = ecoule_us(maintenant_us, e->t_demande_annonce_us)
                            >= e->reglages.annonce_timeout_us;
        if (e->annonce_confirmee || expire) {
            if (!e->annonce_confirmee) {
                /* Mode degrade EXPLICITE (CDC ENF-306) : on s'endort sans que
                 * l'emission ait ete confirmee. Le compteur part dans la trame
                 * d'etat, donc la station sol saura que ce silence-la etait
                 * annonce « au mieux » et non garanti. */
                incrementer_saturant(&e->nb_annonces_non_confirmees);
            }
            const EtatSysteme cible = e->annonce_cible;
            e->annonce_en_attente = false;
            e->annonce_confirmee  = false;
            transitionner(e, cible,
                          (cible == ETAT_SOMMEIL) ? MOTIF_INACTIVITE_LONGUE
                                                  : MOTIF_INACTIVITE,
                          maintenant_us, transition);
            return true;
        }
        return false;   /* on attend l'annonce, rien d'autre ne se decide */
    }

    /* --- 2. Energie critique --------------------------------------------- */
    if (e->energie.tension_critique && e->etat == ETAT_ARME) {
        /* ⚠️ Volontairement : ARME -> STAND, mais JAMAIS RUN -> autre chose.
         * Interrompre un run de 10,3 s garantit de le perdre, alors qu'un
         * armement sur un pack mourant garantit seulement de perdre le run
         * SUIVANT. On desarme donc avant, jamais pendant.
         * La vidange d'urgence du tampon (CDC ENF-308) est declenchee par
         * l'application sur `energie.tension_critique`, independamment. */
        transitionner(e, ETAT_STAND, MOTIF_ENERGIE_CRITIQUE, maintenant_us, transition);
        return true;
    }

    /* --- 3. Temporisations ------------------------------------------------ */
    switch (e->etat) {
    case ETAT_STAND: {
        const uint64_t inactif = ecoule_us(maintenant_us, e->t_derniere_activite_us);
        /* ⚠️ PAS DE VEILLE SOUS ALIMENTATION EXTERNE — voir le commentaire de
           `etats_signaler_alimentation_externe` dans etats.h. La veille est une
           ECONOMIE D'ENERGIE ; branche en USB elle n'economise rien et ne fait
           qu'eteindre l'ecran au stand pendant qu'on travaille dessus. */
        if (inactif >= e->reglages.veille_apres_us && !e->alimentation_externe) {
            demander_annonce(e, ETAT_VEILLE, maintenant_us);
        }
        break;
    }
    case ETAT_VEILLE: {
#if AIRC_ETATS_SOMMEIL_ATTEIGNABLE
        const uint64_t inactif = ecoule_us(maintenant_us, e->t_derniere_activite_us);
        if (inactif >= e->reglages.sommeil_apres_us) {
            demander_annonce(e, ETAT_SOMMEIL, maintenant_us);
        }
#else
        /* ⚠️ etats.h §0 — le passage en SOMMEIL est RETIRE. Le vehicule reste
         * en VEILLE aussi longtemps qu'il est immobile : joignable par la
         * station sol, fix GNSS conserve, reveil immediat au premier mouvement.
         * C'est ce qui compte le plus en usage loisir, ou les arrets sont
         * nombreux et longs et ou une voiture injoignable au fond du terrain
         * coute la fin de la session.
         * L'ancien code demandait ici l'annonce d'endormissement puis
         * transitionnait vers un etat sans sortie. */
#endif
        break;
    }
    case ETAT_SOMMEIL: {
        /* ⚠️ ETAT NON ATTEIGNABLE (etats.h §0) : aucune transition de ce fichier
         * n'y conduit. S'il est malgre tout observe — restauration d'un etat
         * lu ailleurs, version future, defaut — on en SORT, en un tour
         * d'entretien (typiquement 100 ms), plutot que d'y rester.
         * Un etat sans sortie est un vehicule perdu ; un etat qu'on quitte est
         * au pire une transition de trop, journalisee et rejugeable. */
        transitionner(e, ETAT_STAND, MOTIF_REVEIL_SOMMEIL, maintenant_us, transition);
        e->t_derniere_activite_us = maintenant_us;
        return true;
    }
    case ETAT_REFROIDISSEMENT: {
        if (ecoule_us(maintenant_us, e->t_entree_etat_us) >= e->reglages.refroidissement_us) {
            transitionner(e, ETAT_STAND, MOTIF_REFROIDISSEMENT_FINI, maintenant_us, transition);
            e->t_derniere_activite_us = maintenant_us;
            return true;
        }
        break;
    }
    case ETAT_BOOT:
    case ETAT_ARME:
    case ETAT_RUN:
    case ETAT_NB:
    default:
        /* ⚠️ CDC EF-254 : aucune temporisation d'economie d'energie n'existe
         * en ARME ni en RUN. L'absence de code ici est intentionnelle et
         * doublee par le `static_assert` sur la table des politiques. */
        break;
    }

    return false;
}

/* ===========================================================================
 *  7. STIMULI
 * ========================================================================= */

void etats_signaler_activite(Etats *e, uint64_t maintenant_us, SourceActivite source)
{
    if (e == NULL) return;
    (void)source;   /* la source est journalisee par l'appelant, pas ici */

    e->t_maintenant_us        = maintenant_us;
    e->t_derniere_activite_us = maintenant_us;

    /* Une activite pendant l'attente d'annonce annule l'endormissement : la
     * voiture a bouge, il n'y a plus de raison de dormir — et surtout plus de
     * raison d'annoncer un silence qui n'aura pas lieu. */
    if (e->annonce_en_attente) {
        e->annonce_en_attente = false;
        e->annonce_confirmee  = false;
    }

    if (e->etat == ETAT_VEILLE) {
        transitionner(e, ETAT_STAND, MOTIF_ACTIVITE, maintenant_us, NULL);
    } else if (e->etat == ETAT_SOMMEIL) {
        /* ⚠️ SOMMEIL n'est plus atteignable (etats.h §0), mais s'il l'etait, un
         * mouvement, un bouton ou une commande sol DOIVENT en sortir. C'est
         * exactement ce qui manquait : le mouvement etait bien detecte et
         * remonte (principal.cpp, ACTIVITE_MOUVEMENT) et ne declenchait rien.
         * Le motif reste MOTIF_REVEIL_SOMMEIL et non MOTIF_ACTIVITE : a
         * l'analyse, on doit pouvoir distinguer un reveil de veille d'un reveil
         * de sommeil. */
        transitionner(e, ETAT_STAND, MOTIF_REVEIL_SOMMEIL, maintenant_us, NULL);
    }
}

bool etats_armer(Etats *e, uint64_t maintenant_us, const ConditionsArmement *c,
                 MotifRefusArmement *motif)
{
    MotifRefusArmement m = REFUS_AUCUN;

    if (e == NULL || c == NULL) {
        if (motif != NULL) *motif = REFUS_ETAT_INCOMPATIBLE;
        return false;
    }
    e->t_maintenant_us = maintenant_us;

    /* L'ordre des controles est celui du diagnostic le plus utile a
     * l'operateur : d'abord ce qui se corrige au stand, ensuite ce qui depend
     * de l'environnement. */
    /* ⚠️ SOMMEIL est accepte comme etat de depart (etats.h §0). Il n'est plus
     * atteignable, mais un ordre d'armement ne doit PAS etre refuse au motif
     * d'un etat dont on garantit par ailleurs qu'on sort : un refus laisserait
     * le pilote sans recours et sans explication utilisable. */
    if (!e->reglages_valides)                    m = REFUS_REGLAGES_INVALIDES;
    else if (e->etat != ETAT_STAND && e->etat != ETAT_VEILLE &&
             e->etat != ETAT_SOMMEIL)            m = REFUS_ETAT_INCOMPATIBLE;
    else if (!c->autotest_ok || !e->autotest_ok) m = REFUS_AUTOTEST;
    else if (!c->config_crc_valide)              m = REFUS_CONFIG_INVALIDE;
    else if (!c->parametres_vehicule_complets)   m = REFUS_PARAMETRES_INCOMPLETS;
    else if (!c->sources_obligatoires_presentes) m = REFUS_SOURCES_ABSENTES;
    else if (!c->terrain_charge)                 m = REFUS_TERRAIN_ABSENT;
    else if (!c->position_dans_terrain)          m = REFUS_HORS_TERRAIN;
    else if (!c->fix_gnss_suffisant)             m = REFUS_FIX_INSUFFISANT;
    else if (!c->stockage_pret)                  m = REFUS_STOCKAGE;
    else if (e->energie.tension_critique)        m = REFUS_ENERGIE_CRITIQUE;

    e->dernier_refus = m;
    if (motif != NULL) *motif = m;

    if (m != REFUS_AUCUN) {
        incrementer_saturant(&e->nb_refus_armement);
        return false;
    }

    /* ⚠️ CDC EF-254 : l'armement retablit IMMEDIATEMENT la pleine cadence.
     * C'est la table des politiques qui le garantit — ETAT_ARME est
     * CADENCE_PLEINE + GNSS_PLEIN + aucun sommeil autorise. L'appelant applique
     * la nouvelle politique des le retour de cette fonction. */
    e->annonce_en_attente = false;
    e->annonce_confirmee  = false;
    e->t_derniere_activite_us = maintenant_us;
    transitionner(e, ETAT_ARME, MOTIF_ARMEMENT, maintenant_us, NULL);
    return true;
}

bool etats_desarmer(Etats *e, uint64_t maintenant_us)
{
    if (e == NULL) return false;
    e->t_maintenant_us = maintenant_us;
    if (e->etat != ETAT_ARME) return false;
    e->t_derniere_activite_us = maintenant_us;
    transitionner(e, ETAT_STAND, MOTIF_DESARMEMENT, maintenant_us, NULL);
    return true;
}

bool etats_debut_run(Etats *e, uint64_t horodatage_us)
{
    if (e == NULL) return false;
    /* Un run ne demarre QUE depuis ARME. C'est ce qui garantit que le
     * pre-declenchement tournait deja (CDC EF-203) et qu'aucun run ne peut
     * naitre d'un coup de pied dans la voiture au stand. */
    if (e->etat != ETAT_ARME) return false;
    e->t_derniere_activite_us = horodatage_us;
    transitionner(e, ETAT_RUN, MOTIF_DEBUT_RUN, horodatage_us, NULL);
    return true;
}

bool etats_fin_run(Etats *e, uint64_t horodatage_us)
{
    if (e == NULL) return false;
    if (e->etat != ETAT_RUN) return false;
    e->t_derniere_activite_us = horodatage_us;
    transitionner(e, ETAT_REFROIDISSEMENT, MOTIF_FIN_RUN, horodatage_us, NULL);
    return true;
}

/* ===========================================================================
 *  8. ANNONCE D'ENDORMISSEMENT — CDC EF-255
 * ========================================================================= */

bool etats_annonce_en_attente(const Etats *e, EtatSysteme *cible)
{
    if (e == NULL || !e->annonce_en_attente || e->annonce_confirmee) return false;
    if (cible != NULL) *cible = e->annonce_cible;
    return true;
}

void etats_annonce_emise(Etats *e, uint64_t maintenant_us)
{
    if (e == NULL || !e->annonce_en_attente) return;
    e->t_maintenant_us   = maintenant_us;
    e->annonce_confirmee = true;
    /* La transition elle-meme se fait au prochain `etats_maj`, pour que TOUTE
     * transition sorte par le meme chemin et soit journalisee de la meme
     * facon. */
}

/* ===========================================================================
 *  9. ENERGIE — CDC EF-256, EF-257, ENF-308
 * ========================================================================= */

/* Etat de charge en pour mille, par interpolation lineaire sur la courbe OCV.
 * Hors domaine : borne a 0 ou 1000 — c'est un bornage EXPLICITE d'une courbe
 * d'etalonnage, pas un bornage de donnee brute (ENF-301 ne s'applique pas
 * ici : la mesure, elle, est journalisee telle quelle). */
static uint32_t soc_pmille_depuis_ocv(const EtatsReglages *r, uint32_t ocv_mv)
{
    if (ocv_mv <= r->tension_ocv_mv[0]) return 0u;
    const unsigned dernier = ETATS_OCV_NB_POINTS - 1u;
    if (ocv_mv >= r->tension_ocv_mv[dernier]) return 1000u;

    for (unsigned i = 1u; i <= dernier; ++i) {
        if (ocv_mv < r->tension_ocv_mv[i]) {
            const uint32_t bas   = r->tension_ocv_mv[i - 1u];
            const uint32_t haut  = r->tension_ocv_mv[i];
            /* Chaque intervalle vaut 100 pour mille (11 points, 10 segments). */
            const uint32_t base  = (uint32_t)(i - 1u) * 100u;
            const uint32_t delta = haut - bas;   /* > 0 : courbe verifiee croissante */
            return base + ((ocv_mv - bas) * 100u) / delta;
        }
    }
    return 1000u;
}

/* Intervalle maximal integrable d'un coup. Au-dela, on ignore ce qui s'est
 * passe pendant le trou plutot que de l'extrapoler : 5 s a 106 mA valent
 * 0,15 mAh, negligeable ; 5 minutes de trou vaudraient 8,8 mAh, et une
 * extrapolation les inventerait. */
#define ETATS_DT_ENERGIE_MAX_US  ((uint64_t)5 * 1000000u)

void etats_maj_energie(Etats *e, uint64_t maintenant_us, bool mesure_valide,
                       uint16_t tension_mv, int16_t courant_ma)
{
    if (e == NULL) return;
    e->t_maintenant_us = maintenant_us;

    EstimationEnergie *g = &e->energie;

    if (!mesure_valide) {
        /* ⚠️ On n'entretient PAS la derniere estimation : elle vieillirait en
         * silence et resterait affichee comme si elle etait fraiche. Le
         * capteur est muet, on le dit (CDC ENF-306). */
        g->valide                = false;
        g->motif                 = (uint8_t)ENERGIE_SOURCE_ABSENTE;
        g->sous_seuil_autonomie  = false;
        g->tension_critique      = false;   /* inconnue, pas « fausse » */
        g->autonomie_restante_s  = 0u;
        g->charge_restante_pct   = 0u;
        e->mesure_energie_amorcee = false;  /* le prochain dt ne couvrira pas le trou */
        incrementer_saturant(&e->nb_trous_comptage);
        return;
    }

    g->tension_mv       = tension_mv;
    g->courant_ma       = courant_ma;
    g->tension_critique = (tension_mv <= e->reglages.tension_critique_mv);

    /* --- comptage coulometrique ------------------------------------------ */
    if (e->mesure_energie_amorcee) {
        const uint64_t dt_us = ecoule_us(maintenant_us, e->t_derniere_mesure_energie_us);
        if (dt_us <= ETATS_DT_ENERGIE_MAX_US) {
            /* Un courant negatif (charge) diminue la charge consommee : c'est
             * physiquement correct et volontaire. */
            e->charge_consommee_ma_us += (int64_t)courant_ma * (int64_t)dt_us;
        } else {
            /* Trou de mesure : le comptage n'est plus fiable. On ne l'invente
             * pas — on invalide l'origine, quitte a la reacquerir plus bas des
             * que la carte repasse au repos. */
            e->soc_initial_connu = false;
            incrementer_saturant(&e->nb_trous_comptage);
        }
    }
    e->t_derniere_mesure_energie_us = maintenant_us;
    e->mesure_energie_amorcee       = true;

    /* --- moyenne glissante du courant ------------------------------------ *
     * Filtre exponentiel entier de constante 64 echantillons. La tension et le
     * courant sont acquis a >= 1 Hz (CDC EF-109), donc ~64 s : assez long pour
     * absorber une rafale de 10 s, assez court pour suivre un changement
     * d'etat. Division et non decalage : le decalage a droite d'un negatif
     * n'est pas portable. */
    const int32_t courant_x256 = (int32_t)courant_ma * 256;
    if (!e->courant_moyen_amorce) {
        e->courant_moyen_ma_x256 = courant_x256;
        e->courant_moyen_amorce  = true;
    } else {
        e->courant_moyen_ma_x256 += (courant_x256 - e->courant_moyen_ma_x256) / 64;
    }

    /* --- acquisition ou reacquisition de l'etat de charge initial --------- */
    if (!e->soc_initial_connu) {
        bool ocv_exploitable = false;
        uint32_t ocv_mv = tension_mv;

        const int32_t courant_abs = (courant_ma < 0) ? -(int32_t)courant_ma
                                                     :  (int32_t)courant_ma;
        if (courant_abs <= (int32_t)e->reglages.courant_repos_max_ma) {
            ocv_exploitable = true;
        } else if (e->reglages.resistance_interne_mohm > 0u) {
            /* U_vide = U_mesuree + I * R, avec I > 0 en decharge.
             * mA x mOhm = µV, d'ou la division par 1000 pour des millivolts. */
            const int32_t correction_mv =
                ((int32_t)courant_ma * (int32_t)e->reglages.resistance_interne_mohm) / 1000;
            const int32_t corrigee = (int32_t)tension_mv + correction_mv;
            if (corrigee > 0) {
                ocv_mv = (uint32_t)corrigee;
                ocv_exploitable = true;
            }
        }

        if (ocv_exploitable) {
            e->soc_initial_pmille     = soc_pmille_depuis_ocv(&e->reglages, ocv_mv);
            e->charge_consommee_ma_us = 0;
            e->soc_initial_connu      = true;
        } else {
            /* ⚠️ Aucun pourcentage n'est publie. Un « 78 % » invente ne fait
             * pas planter : il fait decider sur du faux. */
            g->valide               = false;
            g->motif                = (uint8_t)ENERGIE_SOC_INITIAL_INCONNU;
            g->sous_seuil_autonomie = false;
            g->autonomie_restante_s = 0u;
            g->charge_restante_pct  = 0u;
            g->charge_consommee_mah = 0u;
            return;
        }
    }

    /* --- charge restante -------------------------------------------------- */
    const uint32_t capacite_utile_mah =
        (uint32_t)(((uint64_t)e->reglages.capacite_batterie_mah *
                    (uint64_t)e->reglages.fraction_exploitable_pmille) / 1000u);
    if (capacite_utile_mah == 0u) {
        g->valide               = false;
        g->motif                = (uint8_t)ENERGIE_CAPACITE_INCONNUE;
        g->sous_seuil_autonomie = false;
        return;
    }

    /* 1 mAh = 3600 s x 1 mA = 3,6e9 mA.µs */
    const int64_t consommee_mah = e->charge_consommee_ma_us / 3600000000LL;
    g->charge_consommee_mah = (consommee_mah > 0) ? (uint32_t)consommee_mah : 0u;

    int64_t restante_mah =
        (int64_t)(((uint64_t)capacite_utile_mah * (uint64_t)e->soc_initial_pmille) / 1000u)
        - consommee_mah;
    if (restante_mah < 0) restante_mah = 0;
    if (restante_mah > (int64_t)capacite_utile_mah) restante_mah = (int64_t)capacite_utile_mah;

    g->charge_restante_pct = (uint8_t)((restante_mah * 100) / (int64_t)capacite_utile_mah);

    /* --- autonomie -------------------------------------------------------- */
    const int32_t courant_moyen_ma = e->courant_moyen_ma_x256 / 256;
    if (courant_moyen_ma < 0) {
        /* En charge : une « autonomie restante » n'a pas de sens. On publie
         * l'etat de charge par le champ dedie, et pas de duree. */
        g->valide               = false;
        g->motif                = (uint8_t)ENERGIE_EN_CHARGE;
        g->autonomie_restante_s = 0u;
        g->sous_seuil_autonomie = false;
        return;
    }
    if (courant_moyen_ma == 0) {
        g->valide               = false;
        g->motif                = (uint8_t)ENERGIE_CONSOMMATION_NULLE;
        g->autonomie_restante_s = 0u;
        g->sous_seuil_autonomie = false;
        return;
    }

    g->autonomie_restante_s = (uint32_t)((restante_mah * 3600) / courant_moyen_ma);
    g->valide               = true;
    g->motif                = (uint8_t)ENERGIE_VALIDE;
    /* CDC EF-257 — l'alerte CAUTION est levee par l'appelant sur ce drapeau ;
     * elle n'a de sens que si l'estimation est valide. */
    g->sous_seuil_autonomie = (g->charge_restante_pct < e->reglages.seuil_autonomie_pct);
}

void etats_signaler_alimentation_externe(Etats *e, bool presente)
{
    if (e == NULL) { return; }
    e->alimentation_externe = presente;
}

const EstimationEnergie *etats_energie(const Etats *e)
{
    static const EstimationEnergie AUCUNE = {
        false, (uint8_t)ENERGIE_SOURCE_ABSENTE, 0u, 0, 0u, 0u, 0u, false, false
    };
    return (e != NULL) ? &e->energie : &AUCUNE;
}

/* ===========================================================================
 *  10. LECTURES
 * ========================================================================= */

EtatSysteme etats_courant(const Etats *e)
{
    return (e != NULL) ? e->etat : ETAT_BOOT;
}

uint16_t etats_cadence_imu_hz(const Etats *e)
{
    if (e == NULL) return 0u;
    switch ((ClasseCadence)etats_politique(e->etat)->classe_cadence_imu) {
    case CADENCE_PLEINE:          return e->reglages.cadence_imu_pleine_hz;
    case CADENCE_REDUITE:         return e->reglages.cadence_imu_reduite_hz;
    case CADENCE_REVEIL_MOUVEMENT:return 0u;  /* interruption seule, pas d'ODR */
    case CADENCE_ARRET:           return 0u;
    }
    return 0u;
}

uint16_t etats_cadence_gnss_hz(const Etats *e)
{
    if (e == NULL) return 0u;
    switch ((ModeGnssEtat)etats_politique(e->etat)->mode_gnss) {
    case GNSS_PLEIN:    return e->reglages.cadence_gnss_pleine_hz;
    case GNSS_ECONOMIE: return e->reglages.cadence_gnss_economie_hz;
    case GNSS_BACKUP:   return 0u;   /* fix PERDU — l'appelant doit le traiter */
    case GNSS_ARRET:    return 0u;
    }
    return 0u;
}

bool etats_sommeil_autorise(const Etats *e)
{
    if (e == NULL) return false;
    if (e->annonce_en_attente) return false;   /* CDC EF-255 : on annonce d'abord */
    const PolitiqueEnergie *p = etats_politique(e->etat);
    return p->veille_legere_autorisee || p->veille_profonde_autorisee;
}

bool etats_oled_allume(const Etats *e)
{
    if (e == NULL) return false;
    if (!etats_politique(e->etat)->oled_allume) return false;
    if (e->etat == ETAT_STAND && e->reglages.oled_eteint_au_stand) return false;
    return true;
}

bool etats_wifi_bt_autorises(const Etats *e)
{
    if (e == NULL) return false;
    return etats_politique(e->etat)->wifi_bt_autorises;
}
