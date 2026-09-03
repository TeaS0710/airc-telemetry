/* ===========================================================================
 *  AI_RC — detections embarquees (implementation)
 *
 *  Voir detections.h pour le contrat et pour la table des valeurs publiees.
 *
 *  DISCIPLINE PARTICULIERE A CE FICHIER
 *
 *  ⚠️ AUCUN FLOTTANT. Pas par dogme : parce que tout est entier ici, que le
 *  temps est en microsecondes sur 64 bits (CDC ENF-106) et que les comparaisons
 *  de normes se font sur des CARRES, ce qui evite une racine par echantillon a
 *  4 kHz tout en donnant exactement le meme resultat — la fonction carre est
 *  monotone sur les positifs. La racine n'est calculee QUE lorsqu'un evenement
 *  est publie, c'est-a-dire quelques fois par run.
 *
 *  ⚠️ AUCUNE ALLOCATION, AUCUN CONTENEUR, AUCUN printf. Le formatage alloue et
 *  prend un temps variable : il n'a rien a faire dans le coeur 1.
 *  ========================================================================= */

#include "detections.h"

#include <string.h>

#include "airc_plausibilite.h"

/* La profondeur de file doit rester une puissance de deux : le modulo devient
 * un masque, donc une instruction. Verifie a la compilation plutot que promis
 * en commentaire. */
static_assert((DET_FILE_EVENEMENTS & (DET_FILE_EVENEMENTS - 1u)) == 0u,
              "DET_FILE_EVENEMENTS doit etre une puissance de deux");
/* La file est indexee sur uint8_t : elle ne peut pas depasser 255. */
static_assert(DET_FILE_EVENEMENTS <= 255u, "file d'evenements trop profonde");
/* Un masque de defaut par bit, dans un uint16_t publie en valeur_a. */
static_assert(DET_NB_DEFAUTS <= 16u, "trop de causes de defaut pour un masque 16 bits");
static_assert(DET_NB_CAUSES_ENCOCHE <= 8u, "trop de causes d'encoche pour un masque 8 bits");

/* ===========================================================================
 *  0. OUTILS ENTIERS
 * ========================================================================= */

static void incrementer_saturant(uint32_t *compteur)
{
    if (*compteur < 0xFFFFFFFFu) (*compteur)++;
}

static int32_t valeur_absolue(int32_t v)
{
    /* Ecrit ainsi et non `-v` : la negation de INT32_MIN deborde. */
    return (v < 0) ? (int32_t)(-(int64_t)v) : v;
}

static int32_t borner_int32(int64_t v)
{
    if (v >  2147483647LL) return  2147483647;
    if (v < -2147483648LL) return -2147483647 - 1;
    return (int32_t)v;
}

/* Racine carree entiere, methode par restauration bit a bit.
 * Deterministe (nombre d'iterations fixe), sans division, sans flottant.
 * Appelee uniquement a la publication d'un evenement. */
static uint32_t racine_entiere(uint64_t v)
{
    uint64_t reste    = v;
    uint64_t resultat = 0;
    uint64_t bit      = (uint64_t)1 << 62;

    while (bit > reste) bit >>= 2;
    while (bit != 0u) {
        if (reste >= resultat + bit) {
            reste    -= resultat + bit;
            resultat  = (resultat >> 1) + bit;
        } else {
            resultat >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)resultat;
}

/* Duree ecoulee, protegee contre un horodatage qui recule. */
static uint64_t ecoule_us(uint64_t maintenant_us, uint64_t depuis_us)
{
    return (maintenant_us >= depuis_us) ? (maintenant_us - depuis_us) : 0u;
}

/* Nombre d'echantillons correspondant a une duree, a une cadence donnee.
 * Borne a 1 au minimum : une duree configuree plus courte que la periode
 * d'echantillonnage ne peut pas exiger « zero confirmation ». */
static uint16_t echantillons_pour(uint32_t duree_us, uint16_t cadence_hz)
{
    if (cadence_hz == 0u) return 1u;
    uint64_t n = ((uint64_t)duree_us * (uint64_t)cadence_hz) / 1000000u;
    if (n < 1u)     n = 1u;
    if (n > 65535u) n = 65535u;
    return (uint16_t)n;
}

static int32_t seuil_retour_superieur(int32_t seuil, uint16_t hysteresis_pmille)
{
    return borner_int32((int64_t)seuil * (int64_t)(1000u - hysteresis_pmille) / 1000);
}

static int32_t seuil_retour_inferieur(int32_t seuil, uint16_t hysteresis_pmille)
{
    return borner_int32((int64_t)seuil * (int64_t)(1000u + hysteresis_pmille) / 1000);
}

/* ===========================================================================
 *  1. LA PRIMITIVE DE CONFIRMATION — CDC EF-409
 * ========================================================================= */

void detecteur_seuil_init(DetecteurSeuil *d, int32_t seuil, int32_t seuil_retour,
                          uint16_t n_actif, uint16_t n_retour, SensSeuil sens)
{
    if (d == NULL) return;
    d->seuil        = seuil;
    d->seuil_retour = seuil_retour;
    d->n_actif      = (n_actif  == 0u) ? 1u : n_actif;
    d->n_retour     = (n_retour == 0u) ? 1u : n_retour;
    d->compteur     = 0u;
    d->sens         = (uint8_t)sens;
    d->actif        = false;
}

TransitionSeuil detecteur_seuil_maj(DetecteurSeuil *d, int32_t valeur)
{
    if (d == NULL) return DET_RIEN;

    const bool superieur = (d->sens == (uint8_t)DET_SENS_SUPERIEUR);

    if (!d->actif) {
        const bool franchi = superieur ? (valeur >= d->seuil) : (valeur <= d->seuil);
        if (franchi) {
            if (d->compteur < 65535u) d->compteur++;
            if (d->compteur >= d->n_actif) {
                d->actif    = true;
                d->compteur = 0u;
                return DET_ACTIVATION;
            }
        } else {
            /* ⚠️ Remise a zero, pas decrementation : EF-409 exige N
             * confirmations CONSECUTIVES. Un echantillon en dessous casse la
             * serie — sinon un signal bruite finirait par accumuler N
             * franchissements epars et declencherait sur du bruit. */
            d->compteur = 0u;
        }
        return DET_RIEN;
    }

    /* Retour au calme : seuil DISTINCT (hysteresis) et compte DISTINCT. */
    const bool calme = superieur ? (valeur <= d->seuil_retour)
                                 : (valeur >= d->seuil_retour);
    if (calme) {
        if (d->compteur < 65535u) d->compteur++;
        if (d->compteur >= d->n_retour) {
            d->actif    = false;
            d->compteur = 0u;
            return DET_RETOUR;
        }
    } else {
        d->compteur = 0u;
    }
    return DET_RIEN;
}

/* ===========================================================================
 *  2. NOMS
 * ========================================================================= */

const char *detections_nom_defaut(uint16_t bit_defaut)
{
    switch (bit_defaut) {
    case DET_DEF_SD_ABSENTE:         return "carte SD absente";
    case DET_DEF_SD_SATUREE:         return "carte SD saturee";
    case DET_DEF_SOUS_TENSION:       return "sous-tension";
    case DET_DEF_CAPTEUR_MUET:       return "capteur muet";
    case DET_DEF_TAMPON_SATURE:      return "tampon proche de la saturation";
    case DET_DEF_AUTONOMIE_BASSE:    return "autonomie sous le seuil";
    case DET_DEF_AUTONOMIE_INCONNUE: return "autonomie non estimable";
    case DET_DEF_CHARGE_CPU:         return "charge processeur excessive";
    case DET_DEF_DEMANDE_MODE_PERDUE: return "demande de mode radio perdue";
    case DET_DEF_BUDGET_RADIO:       return "cadence radio intenable sous le plafond";
    default:                         return "defaut inconnu";
    }
}

const char *detections_nom_cause_encoche(uint8_t bit_cause)
{
    switch (bit_cause) {
    case DET_ENCOCHE_CAUSE_DESYNC_ESC:      return "desynchronisation d'un ESC";
    case DET_ENCOCHE_CAUSE_LEVEE_GAZ:       return "levee de gaz du pilote";
    case DET_ENCOCHE_CAUSE_REPLI_THERMIQUE: return "repli thermique d'un controleur";
    case DET_ENCOCHE_CAUSE_PERTE_ADHERENCE: return "perte d'adherence";
    default:                                return "cause inconnue";
    }
}

const char *detections_nom_motif_reglage(MotifReglageDetection motif)
{
    switch (motif) {
    case DET_REGLAGE_OK:            return "aucun";
    case DET_REGLAGE_CADENCE_NULLE: return "cadence nulle";
    case DET_REGLAGE_CONFIRMATIONS: return "nombre de confirmations nul";
    case DET_REGLAGE_HYSTERESIS:    return "hysteresis hors domaine";
    case DET_REGLAGE_SEUIL_ABSURDE: return "seuil hors domaine";
    case DET_REGLAGE_DUREE_ABSURDE: return "duree hors domaine";
    }
    return "inconnu";
}

/* ===========================================================================
 *  3. ENCOCHE DE PUISSANCE — la liste de ce qu'on ne sait pas — CDC EF-612d
 * ========================================================================= */

uint8_t detections_encoche_causes_indepartageables(uint16_t sources_presentes)
{
    uint8_t causes = DET_ENCOCHE_CAUSE_DESYNC_ESC
                   | DET_ENCOCHE_CAUSE_LEVEE_GAZ
                   | DET_ENCOCHE_CAUSE_REPLI_THERMIQUE
                   | DET_ENCOCHE_CAUSE_PERTE_ADHERENCE;

    /* ⚠️ En phase A — carte seule — AUCUNE source declarable au registre
     * (airc_registre.h) ne discrimine ces quatre causes : il n'existe ni
     * commande de gaz, ni regime moteur, ni temperature de controleur. Le
     * masque est donc integral, et il le restera tant que le registre ne
     * contiendra que les sources de la phase A.
     *
     * En phase B, l'entree pilote (CDC EF-111) ecartera la levee de gaz : ce
     * jour-la, cette fonction est le SEUL endroit a modifier. C'est la raison
     * d'etre de son argument, aujourd'hui inutilise. */
    (void)sources_presentes;
    return causes;
}

/* ===========================================================================
 *  4. REGLAGES
 * ========================================================================= */

void detections_reglages_defaut(DetectionsReglages *r)
{
    if (r == NULL) return;
    memset(r, 0, sizeof(*r));

    /* config/vehicule-A.cfg [acquisition] */
    r->cadence_accel_hz = 4000u;
    r->cadence_gyro_hz  = 1000u;
    r->cadence_gnss_hz  = 10u;

    /* config/vehicule-A.cfg [detections] confirmations = 3.
     * A 4 kHz cela fait 750 us : assez pour tuer un echantillon isole, bien
     * trop court pour manquer un impact, qui dure plusieurs millisecondes. */
    r->confirmations        = 3u;
    /* Voies lentes : 3 confirmations a 10 Hz = 300 ms. */
    r->confirmations_lentes = 3u;
    /* 20 % d'ecart entre le seuil d'aller et celui du retour. Sous 10 % le
     * battement autour du seuil reapparait ; au-dela de 30 % le retour au
     * calme devient tardif au point de masquer un second evenement. */
    r->hysteresis_pmille    = 200u;

    /* config/vehicule-A.cfg [detections] seuil_impact_mg = 12000 (12 g).
     * Le capteur ecrete a 15,5 g (robustesse.md §4.2) : le seuil est donc sous
     * l'ecretage, ce qui garantit que l'impact est detecte AVANT que la valeur
     * ne devienne inexploitable. */
    r->seuil_impact_mg = 12000;

    /* CDC EF-403 : ‖f‖ proche de zero pendant >= 50 ms.
     * 300 mg et non 0 : en chute libre la force specifique est nulle, mais la
     * vibration moteur subsiste — le moteur tourne toujours en l'air. 300 mg
     * laisse passer cette vibration residuelle sans jamais atteindre le
     * niveau d'un contact roue-sol, qui depasse toujours plusieurs centaines
     * de mg en dynamique. */
    r->seuil_decollage_mg  = 300;
    r->duree_decollage_us  = 50000u;   /* config [detections] seuil_decollage_ms */

    /* config/vehicule-A.cfg [detections] seuil_lacet_mdegs = 400000 (400 deg/s) :
     * au-dela, le vehicule tourne franchement, on commence a integrer. */
    r->seuil_lacet_mdegs   = 400000;
    /* 180 deg d'integrale : c'est la definition meme du tete-a-queue. */
    r->gabarit_lacet_mdeg  = 180000;
    /* 60 deg de roulis : au-dela, aucune roue ne porte plus normalement.
     * 45 deg de tangage : cabrage ou piquage hors de tout domaine roulant. */
    r->gabarit_roulis_mdeg  = 60000;
    r->gabarit_tangage_mdeg = 45000;
    /* 500 ms sans rotation notable remettent l'integrale a zero : sans cela,
     * les virages successifs d'une session touring finiraient par accumuler
     * 180 deg et publieraient un tete-a-queue imaginaire. */
    r->duree_repos_lacet_us = 500000u;

    /* Debut de run — CDC EF-204. Deux conditions simultanees.
     * 1,5 g longitudinal : un lancement de speedrun depasse largement ce
     * niveau, une manipulation au stand ne le tient pas 3 echantillons.
     * 3 m/s : les MAX5 sont sensorless, la voiture roule AVANT que les ESC
     * accrochent (usage.md §3.2) — exiger de la vitesse elimine le cas « on
     * secoue la voiture a l'arret ». */
    r->seuil_debut_accel_mg     = 1500;
    r->seuil_debut_vitesse_mms  = 3000;
    /* Fin de run : 2 m/s pendant 3 s. */
    r->seuil_fin_vitesse_mms    = 2000;
    r->duree_fin_us             = 3000000u;

    /* robustesse.md §4.1 : >= 5 satellites pour un fix exploitable. */
    r->satellites_min = (uint8_t)AIRC_SATELLITES_MIN;
    r->type_fix_min   = 3u;    /* 3 = fix 3D, convention UBX */

    /* --- encoche de puissance — CDC EF-612d ------------------------------ *
     * FENETRE DE MOYENNE : 20 ms.
     * Justification, et c'est la partie qui compte : a 4 kHz, la voie
     * longitudinale est dominee par la vibration moteur (563 a 844 Hz d'ordre
     * mecanique, 1,1 a 1,7 kHz d'ondulation electrique — signaux.md). Une
     * detection de « chute » appliquee au signal brut ne mesurerait que ce
     * bruit. Une moyenne glissante de 20 ms est un filtre a reponse
     * impulsionnelle finie dont le premier zero est a 50 Hz et dont
     * l'attenuation vaut 1/(pi.f.T) au-dela : a 600 Hz, 1/(pi x 600 x 0,02)
     * = 1/37,7, soit -31 dB. La bande utile — une encoche dure des dizaines
     * de millisecondes — passe intacte.
     * ⚠️ Cette moyenne s'applique a une COPIE de travail. La voie brute part
     * au log sans filtrage (CDC ENF-301, ENF-303). */
    r->encoche_moyenne_us        = 20000u;
    /* En dessous de 0,5 g longitudinal, il n'y a pas de traction a perdre :
     * une « chute » depuis ce niveau n'est pas une encoche de puissance. */
    r->encoche_seuil_traction_mg = 500;
    /* Amplitude minimale : 300 mg. Sous ce niveau on ne distingue plus une
     * encoche d'une variation d'adherence ordinaire. */
    r->encoche_chute_mg          = 300;
    /* Au-dela de 200 ms, la chute n'est plus « rapide » : c'est une baisse
     * progressive, qui n'a pas la meme signature ni le meme interet. */
    r->encoche_duree_max_us      = 200000u;
    /* Si l'acceleration descend sous -0,5 g, la decelerations est franche :
     * l'evenement est ECARTE, parce qu'un freinage produit exactement la meme
     * chute et que EF-612d exige « hors freinage ». Les cas ecartes sont
     * comptes (nb_encoches_ecartees_freinage), jamais tus. */
    r->encoche_freinage_mg       = 500;

    /* --- defauts systeme — CDC EF-406 ------------------------------------ */
    r->seuil_tension_basse_mv = 3300u;  /* au-dessus du critique de 3200 mV */
    r->seuil_tampon_pct       = 80u;
    r->seuil_sd_pct           = 90u;
    r->seuil_autonomie_pct    = 20u;    /* config [energie] seuil_autonomie_pct */
    r->seuil_charge_cpu_pct   = 30u;    /* CDC ENF-103 */
    /* ⚠️ 950 POUR MILLE, ET CE CHIFFRE EST UN CONSTAT, PAS UN IDEAL.
     * Le systeme mesure 904 le 2 septembre 2026 : ce seuil est donc FRANCHI
     * des l'allumage, et c'est voulu. Le regler a 900 pour « avoir du vert »
     * reviendrait a graver la perte actuelle dans le contrat et a la rendre
     * invisible — exactement ce qui a permis a ce defaut de survivre au projet
     * entier. Le voyant doit rester allume tant que la perte n'est pas
     * ramenee sous 5 %, ou tant que le CDC n'a pas explicitement accepte
     * davantage. Voir l'audit, « tension de conception EF-101 / FIFO ». */
    r->seuil_cadence_pm       = 950u;
}

bool detections_reglages_verifier(const DetectionsReglages *r,
                                  MotifReglageDetection *motif)
{
    MotifReglageDetection m = DET_REGLAGE_OK;

    if (r == NULL) {
        m = DET_REGLAGE_CADENCE_NULLE;
    } else if (r->cadence_accel_hz == 0u || r->cadence_gyro_hz == 0u ||
               r->cadence_gnss_hz == 0u) {
        m = DET_REGLAGE_CADENCE_NULLE;
    } else if (r->confirmations == 0u || r->confirmations_lentes == 0u) {
        m = DET_REGLAGE_CONFIRMATIONS;
    } else if (r->hysteresis_pmille == 0u || r->hysteresis_pmille >= 1000u) {
        /* 0 : pas d'hysteresis, EF-409 non tenue.
         * 1000 : le seuil de retour tombe a zero, le detecteur ne se
         * desarmerait jamais. */
        m = DET_REGLAGE_HYSTERESIS;
    } else if (r->seuil_impact_mg <= 0 || r->seuil_impact_mg > 40000 ||
               r->seuil_decollage_mg <= 0 || r->seuil_decollage_mg > 40000) {
        /* 40 000 mg : au-dela, le carre depasse la moitie de la capacite d'un
         * int32 et la comparaison sur les carres deborderait. Le capteur
         * ecrete de toute facon a 15,5 g. */
        m = DET_REGLAGE_SEUIL_ABSURDE;
    } else if (r->seuil_lacet_mdegs <= 0 || r->gabarit_lacet_mdeg <= 0 ||
               r->gabarit_roulis_mdeg <= 0 || r->gabarit_tangage_mdeg <= 0 ||
               r->seuil_debut_accel_mg <= 0 || r->seuil_debut_vitesse_mms < 0 ||
               r->seuil_fin_vitesse_mms <= 0 ||
               r->encoche_seuil_traction_mg <= 0 || r->encoche_chute_mg <= 0 ||
               r->encoche_freinage_mg < 0) {
        m = DET_REGLAGE_SEUIL_ABSURDE;
    } else if (r->duree_decollage_us == 0u || r->duree_repos_lacet_us == 0u ||
               r->duree_fin_us == 0u || r->encoche_moyenne_us == 0u ||
               r->encoche_duree_max_us == 0u ||
               r->encoche_duree_max_us <= r->encoche_moyenne_us) {
        /* Une duree maximale de chute plus courte que la fenetre de moyenne
         * rendrait l'encoche indetectable par construction. */
        m = DET_REGLAGE_DUREE_ABSURDE;
    } else if (r->seuil_tampon_pct > 100u || r->seuil_sd_pct > 100u ||
               r->seuil_autonomie_pct > 100u || r->seuil_charge_cpu_pct > 100u) {
        m = DET_REGLAGE_SEUIL_ABSURDE;
    }

    if (motif != NULL) *motif = m;
    return (m == DET_REGLAGE_OK);
}

/* ===========================================================================
 *  5. INHIBITION PAR ETAT — CDC EF-703
 *
 *  Inhibition STRUCTURELLE, a bord : elle empeche l'evenement d'exister. Elle
 *  ne remplace pas l'inhibition des ALERTES, qui est une donnee cote PC
 *  (CDC EF-707, EX-06) et qui change souvent. Ici on n'inhibe que ce qui n'a
 *  aucun sens dans l'etat considere.
 *
 *  Le cas d'ecole : au stand, poser la voiture sur l'etabli depasse 12 g. Sans
 *  cette table, chaque manipulation produirait un « impact » — et une alerte
 *  qui crie faux une fois est ignoree pour toujours.
 * ========================================================================= */
#define DET_ACT_RUN        0x01u   /* debut et fin de run */
#define DET_ACT_DYNAMIQUE  0x02u   /* impact, decollage, tonneau, encoche */
#define DET_ACT_ECRETAGE   0x04u
#define DET_ACT_FIX        0x08u
#define DET_ACT_SYSTEME    0x10u

static const uint16_t DETECTIONS_PAR_ETAT[ETAT_NB] = {
    /* ETAT_BOOT            */ DET_ACT_SYSTEME | DET_ACT_FIX,
    /* ETAT_STAND           */ DET_ACT_SYSTEME | DET_ACT_FIX,
    /* ETAT_VEILLE          */ DET_ACT_SYSTEME | DET_ACT_FIX,
    /* ETAT_SOMMEIL         */ DET_ACT_SYSTEME,
    /* ⚠️ Cette ligne portait « rien ne tourne : la puce dort » — c'etait FAUX :
     * le sommeil profond n'a jamais ete arme, la puce tournait a plein regime
     * pendant que l'etat logique disait SOMMEIL, et toutes les detections
     * etaient neanmoins coupees. L'etat est desormais retire du domaine
     * atteignable (etats.h §0) ; s'il etait tout de meme observe, les
     * detections SYSTEME restent actives — c'est par elles que passe l'annonce
     * du defaut. Ne remettre 0 ici que le jour ou la puce dort VRAIMENT. */
    /* ETAT_ARME            */ DET_ACT_RUN | DET_ACT_DYNAMIQUE | DET_ACT_ECRETAGE
                             | DET_ACT_FIX | DET_ACT_SYSTEME,
    /* ETAT_RUN             */ DET_ACT_RUN | DET_ACT_DYNAMIQUE | DET_ACT_ECRETAGE
                             | DET_ACT_FIX | DET_ACT_SYSTEME,
    /* ETAT_REFROIDISSEMENT */ DET_ACT_ECRETAGE | DET_ACT_FIX | DET_ACT_SYSTEME
};

static uint16_t masque_actif(const Detections *d)
{
    if ((unsigned)d->etat >= (unsigned)ETAT_NB) return 0u;
    return DETECTIONS_PAR_ETAT[d->etat];
}

/* ===========================================================================
 *  6. FILE D'EVENEMENTS
 * ========================================================================= */

static void emettre(Detections *d, uint64_t horodatage_us, uint8_t type,
                    uint8_t gravite, uint16_t drapeaux,
                    int32_t valeur_a, int32_t valeur_b, int32_t seuil)
{
    if (d->file_nb >= DET_FILE_EVENEMENTS) {
        /* ⚠️ On perd le PLUS RECENT, pas le plus ancien. Dans une cascade
         * (impact -> tonneau -> ecretage), le premier evenement est celui qui
         * explique les autres : c'est lui qu'il faut garder. Et la perte est
         * comptee, donc visible dans la trame d'etat (CDC ENF-306). */
        incrementer_saturant(&d->nb_evenements_perdus);
        return;
    }

    DetectionEvenement *e = &d->file[d->file_queue];
    e->horodatage_us    = horodatage_us;
    e->type             = type;
    e->gravite          = gravite;
    e->drapeaux_qualite = drapeaux;
    e->valeur_a         = valeur_a;
    e->valeur_b         = valeur_b;
    e->seuil            = seuil;

    d->file_queue = (uint8_t)((d->file_queue + 1u) % DET_FILE_EVENEMENTS);
    d->file_nb++;
    incrementer_saturant(&d->nb_evenements_emis);
}

bool detections_evenement_suivant(Detections *d, DetectionEvenement *sortie)
{
    if (d == NULL || sortie == NULL || d->file_nb == 0u) return false;
    *sortie = d->file[d->file_tete];
    d->file_tete = (uint8_t)((d->file_tete + 1u) % DET_FILE_EVENEMENTS);
    d->file_nb--;
    return true;
}

uint32_t detections_evenements_perdus(const Detections *d)
{
    return (d != NULL) ? d->nb_evenements_perdus : 0u;
}

/* ===========================================================================
 *  7. INITIALISATION
 * ========================================================================= */

bool detections_init(Detections *d, const DetectionsReglages *reglages,
                     MotifReglageDetection *motif)
{
    if (d == NULL) return false;
    memset(d, 0, sizeof(*d));

    MotifReglageDetection m = DET_REGLAGE_OK;
    const bool ok = detections_reglages_verifier(reglages, &m);
    if (motif != NULL) *motif = m;
    if (!ok) {
        /* ⚠️ Aucun repli sur des valeurs par defaut : un detecteur qui
         * fonctionnerait « a peu pres » sur des seuils que l'operateur croit
         * avoir configures est plus dangereux qu'un detecteur eteint. */
        d->reglages_valides = false;
        return false;
    }

    d->reglages         = *reglages;
    d->reglages_valides = true;
    d->etat             = ETAT_BOOT;

    const DetectionsReglages *r = &d->reglages;
    const uint16_t h = r->hysteresis_pmille;
    const uint16_t n_rapide = r->confirmations;
    const uint16_t n_lent   = r->confirmations_lentes;

    /* --- impact : comparaison sur les CARRES, pour eviter une racine a 4 kHz.
     * (a >= b) <=> (a2 >= b2) pour a, b >= 0 : le resultat est identique. */
    {
        const int64_t s  = (int64_t)r->seuil_impact_mg;
        const int64_t sr = (int64_t)seuil_retour_superieur(r->seuil_impact_mg, h);
        detecteur_seuil_init(&d->det_impact, borner_int32(s * s), borner_int32(sr * sr),
                             n_rapide, n_rapide, DET_SENS_SUPERIEUR);
    }

    /* --- decollage : sens INFERIEUR, N deduit de la DUREE configuree.
     * A 4 kHz, 50 ms = 200 echantillons consecutifs sous le seuil. */
    {
        const int64_t s  = (int64_t)r->seuil_decollage_mg;
        const int64_t sr = (int64_t)seuil_retour_inferieur(r->seuil_decollage_mg, h);
        const uint16_t n = echantillons_pour(r->duree_decollage_us, r->cadence_accel_hz);
        /* Le retour au sol se confirme en `n_rapide` echantillons seulement :
         * l'atterrissage est brutal, il n'a pas besoin de 50 ms pour etre sur,
         * et le retarder retarderait la detection de l'impact qui suit. */
        detecteur_seuil_init(&d->det_decollage, borner_int32(s * s), borner_int32(sr * sr),
                             n, n_rapide, DET_SENS_INFERIEUR);
    }

    /* --- ecretage : entree booleenne (0 ou 1). L'hysteresis ne peut pas etre
     * en amplitude sur un booleen ; elle est TEMPORELLE — le retour exige deux
     * fois plus d'echantillons que l'aller. */
    detecteur_seuil_init(&d->det_ecretage, 1, 1,
                         n_rapide, (uint16_t)(n_rapide * 2u), DET_SENS_SUPERIEUR);

    /* --- debut de run : sur l'acceleration longitudinale, conditionnee par la
     * vitesse (voir detections_maj_accel). */
    detecteur_seuil_init(&d->det_debut_vitesse, r->seuil_debut_accel_mg,
                         seuil_retour_superieur(r->seuil_debut_accel_mg, h),
                         n_rapide, n_rapide, DET_SENS_SUPERIEUR);

    /* --- fin de run : vitesse sous seuil pendant la duree configuree. */
    detecteur_seuil_init(&d->det_fin_vitesse, r->seuil_fin_vitesse_mms,
                         seuil_retour_inferieur(r->seuil_fin_vitesse_mms, h),
                         echantillons_pour(r->duree_fin_us, r->cadence_gnss_hz),
                         n_lent, DET_SENS_INFERIEUR);

    /* --- fix GNSS : hysteresis EXPLICITE d'un satellite, et non
     * proportionnelle — 20 % de 5 satellites vaut 1, mais l'arrondi entier
     * rendrait le reglage muet. Degradation sous `satellites_min`, retour a
     * `satellites_min + 1` : un recepteur qui oscille pile a la limite ne
     * produit pas une rafale d'evenements. */
    detecteur_seuil_init(&d->det_fix,
                         (int32_t)r->satellites_min - 1,
                         (int32_t)r->satellites_min + 1,
                         n_lent, n_lent, DET_SENS_INFERIEUR);

    /* --- defauts systeme : tous booleens, meme logique que l'ecretage. */
    for (unsigned i = 0; i < DET_NB_DEFAUTS; ++i) {
        detecteur_seuil_init(&d->det_defaut[i], 1, 1,
                             n_lent, (uint16_t)(n_lent * 2u), DET_SENS_SUPERIEUR);
    }

    /* --- encoche : nombre d'echantillons par fenetre de moyenne. */
    d->encoche_n_moyenne = echantillons_pour(r->encoche_moyenne_us, r->cadence_accel_hz);

    d->accel_long_mg = 0;
    d->vitesse_sol_mms = 0;
    return true;
}

bool detections_actives(const Detections *d)
{
    return (d != NULL) && d->reglages_valides;
}

void detections_definir_etat(Detections *d, EtatSysteme etat)
{
    if (d == NULL) return;
    d->etat = etat;
}

/* ===========================================================================
 *  8. TERRAIN — CDC EF-902, EF-906
 * ========================================================================= */

void detections_ligne_definir(TerrainLigne *ligne,
                              int32_t latitude_udeg, int32_t longitude_udeg,
                              int32_t cos_cap_x10000, int32_t sin_cap_x10000,
                              int32_t cos_latitude_x10000,
                              int32_t largeur_cm)
{
    if (ligne == NULL) return;
    ligne->latitude_udeg  = latitude_udeg;
    ligne->longitude_udeg = longitude_udeg;
    ligne->cos_cap_x10000 = cos_cap_x10000;
    ligne->sin_cap_x10000 = sin_cap_x10000;
    /* largeur_cm est la largeur TOTALE de la ligne ; on travaille en demi. */
    ligne->demi_largeur_mm = borner_int32(((int64_t)largeur_cm * 10) / 2);
    /* Un microdegre de longitude vaut un microdegre de latitude fois le cosinus
     * de la latitude. Precalcul unique, hors temps reel. */
    ligne->centieme_mm_par_udeg_lon =
        borner_int32(((int64_t)DET_CENTIEME_MM_PAR_UDEG_LAT * cos_latitude_x10000) / 10000);
    ligne->definie = (largeur_cm > 0);
}

void detections_terrain_charger(Detections *d, const DetectionsTerrain *terrain)
{
    if (d == NULL || terrain == NULL) return;
    d->terrain = *terrain;
    d->distances_precedentes_valides = false;
}

void detections_terrain_oublier(Detections *d)
{
    if (d == NULL) return;
    memset(&d->terrain, 0, sizeof(d->terrain));
    d->distances_precedentes_valides = false;
}

/* Distance signee du point a la ligne, le long de la NORMALE, et abscisse le
 * long de la ligne. Les deux en millimetres.
 *
 * Convention, fixee ici une fois pour toutes :
 *   u = ( cos(cap),  sin(cap))  direction de la ligne, dans le plan (Nord, Est)
 *   n = (-sin(cap),  cos(cap))  normale
 *   distance = (p - p0) . n     signe : le passage se lit au changement de signe
 *   abscisse = (p - p0) . u     sert a verifier qu'on franchit DANS la largeur
 *
 * Une erreur de signe ici ne ferait pas planter : elle daterait un
 * franchissement au mauvais moment. D'ou la convention ecrite, et le fait que
 * seul le CHANGEMENT de signe compte, jamais le signe lui-meme. */
static void distance_a_la_ligne(const TerrainLigne *l, int32_t lat_udeg, int32_t lon_udeg,
                                int32_t *distance_mm, int32_t *abscisse_mm)
{
    const int64_t dn_cmm = (int64_t)(lat_udeg - l->latitude_udeg)
                         * (int64_t)DET_CENTIEME_MM_PAR_UDEG_LAT;
    const int64_t de_cmm = (int64_t)(lon_udeg - l->longitude_udeg)
                         * (int64_t)l->centieme_mm_par_udeg_lon;

    const int64_t d = (-(int64_t)l->sin_cap_x10000 * dn_cmm
                       + (int64_t)l->cos_cap_x10000 * de_cmm) / (10000 * 100);
    const int64_t s = ( (int64_t)l->cos_cap_x10000 * dn_cmm
                       + (int64_t)l->sin_cap_x10000 * de_cmm) / (10000 * 100);

    *distance_mm = borner_int32(d);
    *abscisse_mm = borner_int32(s);
}

/* Instant du franchissement, INTERPOLE entre les deux fixes.
 *
 * ⚠️ Sans interpolation, un franchissement serait date a la periode GNSS pres :
 * 100 ms a 10 Hz, soit 9,7 m a 97 m/s. C'est inacceptable pour comparer deux
 * runs. L'interpolation lineaire des distances signees ramene l'erreur a celle
 * de la position elle-meme, ~1,5 m, soit ~15 ms (CDC §2.9.3).
 *
 * ⚠️ Et ~15 ms restent ~15 ms : ce systeme ne produit PAS un chronometrage
 * officiel, et le terrain-GABARIT.cfg le rappelle deja. */
static uint64_t instant_franchissement(uint64_t t_precedent_us, uint64_t t_us,
                                       int32_t d_precedent_mm, int32_t d_mm)
{
    const int64_t a = (int64_t)valeur_absolue(d_precedent_mm);
    const int64_t b = (int64_t)valeur_absolue(d_mm);
    const int64_t somme = a + b;
    if (somme <= 0) return t_us;
    const uint64_t dt = ecoule_us(t_us, t_precedent_us);
    return t_precedent_us + (uint64_t)(((int64_t)dt * a) / somme);
}

/* Vrai si le segment [precedent, courant] traverse la ligne dans sa largeur. */
static bool franchissement(const TerrainLigne *l,
                           int32_t d_precedent_mm, int32_t d_mm,
                           int32_t s_precedent_mm, int32_t s_mm)
{
    if (!l->definie) return false;
    const bool change_de_signe = (d_precedent_mm < 0 && d_mm >= 0)
                              || (d_precedent_mm > 0 && d_mm <= 0);
    if (!change_de_signe) return false;
    /* Il suffit que l'un des deux points soit dans la largeur : a 97 m/s, deux
     * fixes consecutifs sont distants de 9,7 m, et exiger les deux ferait
     * manquer des franchissements en bord de ligne. */
    return (valeur_absolue(s_mm) <= l->demi_largeur_mm)
        || (valeur_absolue(s_precedent_mm) <= l->demi_largeur_mm);
}

/* ===========================================================================
 *  9. VOIE ACCELERATION — impact, decollage, ecretage, encoche, debut de run
 * ========================================================================= */

/* Encoche de puissance : traitement d'une valeur moyennee. Voir la
 * justification de la fenetre dans detections_reglages_defaut.
 *
 * Machine a etats a sommet glissant, sans tampon :
 *   - on retient le SOMMET de l'acceleration longitudinale et son instant ;
 *   - toute valeur superieure devient le nouveau sommet ;
 *   - une chute d'au moins `encoche_chute_mg` sous ce sommet, survenue en
 *     moins de `encoche_duree_max_us`, confirmee, publie l'evenement ;
 *   - une chute qui se prolonge en deceleration franche est ECARTEE et
 *     COMPTEE : c'est un freinage, et EF-612d exige « hors freinage ».
 *
 * L'instant publie est celui du SOMMET — le debut de la chute — parce que
 * c'est l'instant physique de l'evenement, pas celui ou l'algorithme s'en
 * apercoit. Sa resolution est celle de la fenetre de moyenne, 20 ms. */
static void encoche_traiter(Detections *d, int32_t moyenne_mg, uint64_t t_us,
                            uint16_t drapeaux)
{
    const DetectionsReglages *r = &d->reglages;

    if (!d->encoche_sommet_valide) {
        if (moyenne_mg >= r->encoche_seuil_traction_mg) {
            d->encoche_sommet_valide  = true;
            d->encoche_sommet_mg      = moyenne_mg;
            d->encoche_t_sommet_us    = t_us;
            d->encoche_min_mg         = moyenne_mg;
            d->encoche_t_min_us       = t_us;
            d->encoche_confirmations  = 0u;
        }
        return;
    }

    if (moyenne_mg >= d->encoche_sommet_mg) {
        d->encoche_sommet_mg     = moyenne_mg;
        d->encoche_t_sommet_us   = t_us;
        d->encoche_min_mg        = moyenne_mg;
        d->encoche_t_min_us      = t_us;
        d->encoche_confirmations = 0u;
        return;
    }

    if (moyenne_mg < d->encoche_min_mg) {
        d->encoche_min_mg   = moyenne_mg;
        d->encoche_t_min_us = t_us;
    }

    if (ecoule_us(t_us, d->encoche_t_sommet_us) > r->encoche_duree_max_us) {
        /* Trop lent pour etre une encoche : on repart du niveau courant. */
        d->encoche_sommet_valide  = (moyenne_mg >= r->encoche_seuil_traction_mg);
        d->encoche_sommet_mg      = moyenne_mg;
        d->encoche_t_sommet_us    = t_us;
        d->encoche_min_mg         = moyenne_mg;
        d->encoche_t_min_us       = t_us;
        d->encoche_confirmations  = 0u;
        return;
    }

    const int32_t chute_mg = borner_int32((int64_t)d->encoche_sommet_mg - (int64_t)moyenne_mg);
    if (chute_mg < r->encoche_chute_mg) {
        d->encoche_confirmations = 0u;
        return;
    }

    if (d->encoche_confirmations < 255u) d->encoche_confirmations++;
    if (d->encoche_confirmations < d->reglages.confirmations) return;

    if (moyenne_mg < -r->encoche_freinage_mg) {
        /* Freinage : ecarte, mais compte. Le PC verra le compteur dans l'etat
         * systeme et saura que la detection a travaille (CDC ENF-306). */
        incrementer_saturant(&d->nb_encoches_ecartees_freinage);
    } else {
        /* CDC EF-612d — instant, amplitude, temps de transition.
         *   valeur_a = amplitude de la chute, en mg
         *   valeur_b = duree de la transition, en us
         *   seuil    = SOMMET dont on est tombe, en mg
         *
         * ⚠️ Le champ `seuil` porte ici le sommet, et non le seuil de
         * declenchement. Raison : le seuil est une constante de configuration,
         * dont l'empreinte est dans l'en-tete de run (CDC EF-205) — il est donc
         * toujours retrouvable. Le sommet, lui, est une MESURE : personne ne
         * pourra le reconstituer apres coup. Et c'est lui qui permet de
         * calculer l'amplitude RELATIVE exigee par EF-612d.
         *
         * ⚠️ AUCUNE cause n'est attribuee. La liste des causes indepartageables
         * est publiee par detections_encoche_causes_indepartageables(). */
        emettre(d, d->encoche_t_sommet_us, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE,
                1u /* advisory : c'est un fait, pas un diagnostic */, drapeaux,
                chute_mg,
                borner_int32((int64_t)ecoule_us(d->encoche_t_min_us, d->encoche_t_sommet_us)),
                d->encoche_sommet_mg);
    }

    /* Episode consomme : on repart du niveau courant. */
    d->encoche_sommet_valide = (moyenne_mg >= r->encoche_seuil_traction_mg);
    d->encoche_sommet_mg     = moyenne_mg;
    d->encoche_t_sommet_us   = t_us;
    d->encoche_min_mg        = moyenne_mg;
    d->encoche_t_min_us      = t_us;
    d->encoche_confirmations = 0u;
}

void detections_maj_accel(Detections *d, uint64_t horodatage_us,
                          int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
                          uint16_t drapeaux_qualite)
{
    if (d == NULL || !d->reglages_valides) return;

    const DetectionsReglages *r = &d->reglages;
    const uint16_t actif = masque_actif(d);
    uint16_t drapeaux = drapeaux_qualite;

    /* --- controle de coherence temporelle -------------------------------- *
     * ⚠️ Ce n'est PAS un controle de vitesse de variation sur la mesure
     * (ENF-303 l'interdit) : c'est un controle sur l'HORODATAGE. Un ecart
     * aberrant est compte et signale, jamais corrige en silence. */
    const uint32_t periode_us = 1000000u / r->cadence_accel_hz;
    if (d->accel_amorce) {
        const uint64_t dt = ecoule_us(horodatage_us, d->t_accel_precedent_us);
        if (dt == 0u || dt > (uint64_t)periode_us * 4u || dt < (uint64_t)periode_us / 4u) {
            incrementer_saturant(&d->nb_dt_aberrants);
            drapeaux |= AIRC_Q_DEFAUT_TEMPOREL;
        }
    }
    d->t_accel_precedent_us = horodatage_us;
    d->accel_amorce = true;

    d->accel_long_mg = ax_mg;

    /* Norme au carre de la force specifique, en mg^2.
     * Majorant : 3 x 16000^2 = 7,7e8 — un int64 est confortable, et le calcul
     * reste exact. */
    const int64_t norme2 = (int64_t)ax_mg * ax_mg
                         + (int64_t)ay_mg * ay_mg
                         + (int64_t)az_mg * az_mg;

    /* --- ECRETAGE — CDC EF-404 : SIGNALE, valeur CONSERVEE ---------------- */
    if (actif & DET_ACT_ECRETAGE) {
        const int32_t entree = ((drapeaux_qualite & AIRC_Q_ECRETE) != 0u) ? 1 : 0;
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_ecretage, entree);
        if (t == DET_ACTIVATION) {
            /* Quelles voies ? On le determine par comparaison a la pleine
             * echelle du capteur (airc_plausibilite.h) — c'est une lecture,
             * pas une modification. */
            int32_t axes = 0;
            int32_t maximum = 0;
            const int32_t ecretage = (int32_t)AIRC_ACCEL_ECRETAGE;
            if (valeur_absolue(ax_mg) >= ecretage) axes |= 0x1;
            if (valeur_absolue(ay_mg) >= ecretage) axes |= 0x2;
            if (valeur_absolue(az_mg) >= ecretage) axes |= 0x4;
            if (valeur_absolue(ax_mg) > maximum) maximum = valeur_absolue(ax_mg);
            if (valeur_absolue(ay_mg) > maximum) maximum = valeur_absolue(ay_mg);
            if (valeur_absolue(az_mg) > maximum) maximum = valeur_absolue(az_mg);
            emettre(d, horodatage_us, (uint8_t)AIRC_EVT_ECRETAGE, 1u /* advisory */,
                    (uint16_t)(drapeaux | AIRC_Q_ECRETE), axes, maximum, ecretage);
        }
    }

    /* --- IMPACT — CDC EF-401 --------------------------------------------- */
    if (actif & DET_ACT_DYNAMIQUE) {
        /* La crete se compte sur L'EPISODE en cours, pas depuis le debut du
         * run : hors episode, elle repart de zero. Sinon l'evenement publierait
         * le maximum de tout ce qui precede, ce qui n'est pas ce qui l'a
         * declenche — et EF-410 demande les valeurs DECLENCHANTES. */
        if (!d->det_impact.actif && d->det_impact.compteur == 0u) d->norme_crete_mg2 = 0;
        if (norme2 > d->norme_crete_mg2) d->norme_crete_mg2 = norme2;
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_impact, borner_int32(norme2));
        if (t == DET_ACTIVATION) {
            emettre(d, horodatage_us, (uint8_t)AIRC_EVT_IMPACT, 3u /* warning */, drapeaux,
                    (int32_t)racine_entiere((uint64_t)d->norme_crete_mg2),
                    (int32_t)racine_entiere((uint64_t)norme2),
                    r->seuil_impact_mg);
        }

        /* --- DECOLLAGE — CDC EF-403 -------------------------------------- */
        const bool suivi_decollage = d->det_decollage.actif
                                  || (d->det_decollage.compteur > 0u);
        if (suivi_decollage && norme2 < d->norme_min_decollage_mg2) {
            d->norme_min_decollage_mg2 = norme2;
        }
        const TransitionSeuil v = detecteur_seuil_maj(&d->det_decollage, borner_int32(norme2));
        if (!d->det_decollage.actif && d->det_decollage.compteur == 1u) {
            /* Premier echantillon sous le seuil : c'est LUI l'instant physique
             * du decollage, pas celui ou la confirmation aboutit 50 ms plus
             * tard — 50 ms valent 4,9 m a 97 m/s. */
            d->t_debut_decollage_us    = horodatage_us;
            d->norme_min_decollage_mg2 = norme2;
        }
        if (v == DET_ACTIVATION) {
            d->en_vol = true;
            emettre(d, d->t_debut_decollage_us, (uint8_t)AIRC_EVT_DECOLLAGE,
                    2u /* caution */, drapeaux,
                    (int32_t)racine_entiere((uint64_t)d->norme_min_decollage_mg2),
                    borner_int32((int64_t)ecoule_us(horodatage_us, d->t_debut_decollage_us)),
                    r->seuil_decollage_mg);
        } else if (v == DET_RETOUR && d->en_vol) {
            d->en_vol = false;
            emettre(d, horodatage_us, (uint8_t)AIRC_EVT_ATTERRISSAGE,
                    1u /* advisory */, drapeaux,
                    (int32_t)racine_entiere((uint64_t)norme2),
                    borner_int32((int64_t)ecoule_us(horodatage_us, d->t_debut_decollage_us)),
                    r->seuil_decollage_mg);
        }

        /* --- ENCOCHE DE PUISSANCE — CDC EF-612d -------------------------- *
         * Accumulation de la moyenne glissante. Majorant absolu de la somme :
         * 65535 echantillons (borne d'echantillons_pour) x 16000 mg
         * = 1,05e9, sous la capacite d'un int32 — et `borner_int32` couvre le
         * reste. Au reglage nominal, 80 echantillons x 16000 = 1,3e6. */
        if (d->encoche_compteur == 0u) d->encoche_t_debut_fenetre_us = horodatage_us;
        d->encoche_somme_mg = borner_int32((int64_t)d->encoche_somme_mg + (int64_t)ax_mg);
        d->encoche_compteur++;
        if (d->encoche_compteur >= d->encoche_n_moyenne) {
            const int32_t moyenne = d->encoche_somme_mg / (int32_t)d->encoche_compteur;
            encoche_traiter(d, moyenne, horodatage_us, drapeaux);
            d->encoche_somme_mg = 0;
            d->encoche_compteur = 0u;
        }
    } else {
        /* Detections dynamiques inhibees : on remet a zero les accumulateurs
         * pour qu'un changement d'etat ne fasse pas surgir un evenement bati
         * sur des echantillons d'un autre contexte. */
        d->encoche_somme_mg      = 0;
        d->encoche_compteur      = 0u;
        d->encoche_sommet_valide = false;
        d->norme_crete_mg2       = 0;
        d->en_vol                = false;
    }

    /* --- DEBUT DE RUN sur seuils dynamiques — CDC EF-204 ------------------ *
     * Deux conditions simultanees : acceleration longitudinale ET vitesse. La
     * vitesse vient du GNSS (10 Hz), donc elle peut avoir jusqu'a 100 ms
     * d'age — sans consequence, elle ne sert qu'a exclure le cas « on secoue
     * la voiture a l'arret ». */
    if ((actif & DET_ACT_RUN) && !d->run_en_cours) {
        const bool vitesse_ok = (d->vitesse_sol_mms >= r->seuil_debut_vitesse_mms);
        /* Quand la vitesse manque, on presente une valeur qui ne peut pas
         * franchir le seuil : le detecteur voit une serie interrompue, ce qui
         * est exactement le comportement voulu — pas de run sans mouvement. */
        const int32_t critere = vitesse_ok ? ax_mg : (int32_t)(-2147483647 - 1);
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_debut_vitesse, critere);
        if (!d->det_debut_vitesse.actif && d->det_debut_vitesse.compteur == 1u) {
            d->t_candidat_debut_run_us = horodatage_us;
        }
        if (t == DET_ACTIVATION) {
            d->run_en_cours = true;
            emettre(d, d->t_candidat_debut_run_us, (uint8_t)AIRC_EVT_DEBUT_RUN,
                    0u /* info */, drapeaux,
                    ax_mg, d->vitesse_sol_mms, r->seuil_debut_accel_mg);
        }
    }
}

/* ===========================================================================
 *  10. VOIE GYROSCOPE — tonneau et tete-a-queue, CDC EF-402
 * ========================================================================= */

void detections_maj_gyro(Detections *d, uint64_t horodatage_us,
                         int32_t gx_mdegs, int32_t gy_mdegs, int32_t gz_mdegs,
                         uint16_t drapeaux_qualite)
{
    if (d == NULL || !d->reglages_valides) return;
    (void)gx_mdegs;   /* le roulis et le tangage viennent de l'attitude, pas
                       * de l'integration directe : integrer un gyroscope sans
                       * recalage derive de plusieurs degres par minute. */
    (void)gy_mdegs;

    const DetectionsReglages *r = &d->reglages;
    const uint16_t actif = masque_actif(d);
    uint16_t drapeaux = drapeaux_qualite;

    const uint32_t periode_us = 1000000u / r->cadence_gyro_hz;
    uint64_t dt_us = periode_us;
    if (d->gyro_amorce) {
        const uint64_t mesure = ecoule_us(horodatage_us, d->t_gyro_precedent_us);
        if (mesure == 0u || mesure > (uint64_t)periode_us * 4u
                         || mesure < (uint64_t)periode_us / 4u) {
            /* Ecart d'horodatage aberrant. On integre avec la periode
             * NOMINALE — le seul choix qui ne fabrique pas d'angle — et on le
             * DIT : le compteur est journalise et l'echantillon porte le
             * drapeau (CDC ENF-306). */
            incrementer_saturant(&d->nb_dt_aberrants);
            drapeaux |= AIRC_Q_DEFAUT_TEMPOREL;
        } else {
            dt_us = mesure;
        }
    }
    d->t_gyro_precedent_us = horodatage_us;
    d->gyro_amorce = true;

    /* Integrale de la vitesse de lacet, accumulee en mdeg.us pour ne rien
     * perdre a la division. Majorant sur 10 s a pleine echelle :
     * 2e6 mdeg/s x 1e7 us = 2e13 — un int64 tient largement. */
    d->integrale_lacet_mdeg_us += (int64_t)gz_mdegs * (int64_t)dt_us;

    if (valeur_absolue(gz_mdegs) >= r->seuil_lacet_mdegs) {
        d->t_derniere_rotation_us = horodatage_us;
    } else if (ecoule_us(horodatage_us, d->t_derniere_rotation_us)
               >= r->duree_repos_lacet_us) {
        /* ⚠️ Remise a zero indispensable : sans elle, les virages successifs
         * d'une session touring accumuleraient 180 deg et publieraient un
         * tete-a-queue imaginaire. L'integrale ne mesure un tete-a-queue que
         * si elle porte sur UN episode de rotation continue. */
        d->integrale_lacet_mdeg_us = 0;
        d->tonneau_publie = false;
    }

    if ((actif & DET_ACT_DYNAMIQUE) == 0u) {
        d->integrale_lacet_mdeg_us = 0;
        d->tonneau_publie = false;
        return;
    }

    const int32_t lacet_mdeg = borner_int32(d->integrale_lacet_mdeg_us / 1000000);

    /* Depassement du gabarit, exprime en pour mille du gabarit — ce qui permet
     * de faire passer trois criteres heterogenes (lacet integre, roulis,
     * tangage) dans UN seul detecteur a confirmation et hysteresis (EF-409).
     * 1000 = pile au gabarit. */
    int64_t exces = ((int64_t)valeur_absolue(lacet_mdeg) * 1000) / r->gabarit_lacet_mdeg;
    int32_t roulis_publie = DET_VALEUR_INDISPONIBLE;

    if (d->attitude_valide) {
        roulis_publie = valeur_absolue(d->roulis_mdeg);
        const int64_t e_roulis =
            ((int64_t)valeur_absolue(d->roulis_mdeg) * 1000) / r->gabarit_roulis_mdeg;
        const int64_t e_tangage =
            ((int64_t)valeur_absolue(d->tangage_mdeg) * 1000) / r->gabarit_tangage_mdeg;
        if (e_roulis  > exces) exces = e_roulis;
        if (e_tangage > exces) exces = e_tangage;
    }
    /* ⚠️ Si l'attitude n'est pas valide, le critere d'attitude n'est PAS
     * remplace par une valeur par defaut : il est simplement absent, et
     * l'evenement publie DET_VALEUR_INDISPONIBLE en roulis. Le PC saura que
     * la detection reposait sur le seul lacet (CDC ENF-306). */

    if (exces >= 1000 && !d->tonneau_publie) {
        d->tonneau_publie = true;
        emettre(d, horodatage_us, (uint8_t)AIRC_EVT_TONNEAU, 3u /* warning */, drapeaux,
                lacet_mdeg, roulis_publie, r->gabarit_lacet_mdeg);
    } else if (exces < (int64_t)(1000u - r->hysteresis_pmille)) {
        /* Hysteresis distincte au retour : il faut redescendre nettement sous
         * le gabarit avant qu'un nouvel evenement puisse etre publie. */
        d->tonneau_publie = false;
    }
}

void detections_maj_attitude(Detections *d, uint64_t horodatage_us, bool valide,
                             int32_t roulis_mdeg, int32_t tangage_mdeg)
{
    if (d == NULL) return;
    (void)horodatage_us;   /* l'attitude est consommee a la cadence du gyro */
    d->attitude_valide = valide;
    d->roulis_mdeg     = valide ? roulis_mdeg  : DET_VALEUR_INDISPONIBLE;
    d->tangage_mdeg    = valide ? tangage_mdeg : DET_VALEUR_INDISPONIBLE;
}

/* ===========================================================================
 *  11. VOIE GNSS — fix, franchissements de ligne, fin de run
 * ========================================================================= */

void detections_maj_gnss(Detections *d, const EchantillonGnssDet *g)
{
    if (d == NULL || g == NULL || !d->reglages_valides) return;

    const DetectionsReglages *r = &d->reglages;
    const uint16_t actif = masque_actif(d);

    d->vitesse_sol_mms = g->vitesse_sol_mms;

    /* --- QUALITE DU FIX — CDC EF-405 -------------------------------------- *
     * Le critere combine trois informations. Un fix 2D avec 12 satellites
     * n'est pas un fix exploitable : on presente donc 0 satellite au
     * detecteur, ce qui est la traduction honnete de « pas de fix utilisable ». */
    if (actif & DET_ACT_FIX) {
        const bool fix_utilisable = (g->type_fix >= r->type_fix_min)
                                 && ((g->drapeaux_qualite & AIRC_Q_FIX_DEGRADE) == 0u);
        const int32_t critere = fix_utilisable ? (int32_t)g->nb_satellites : 0;
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_fix, critere);
        if (t == DET_ACTIVATION) {
            emettre(d, g->horodatage_us, (uint8_t)AIRC_EVT_FIX_PERDU, 2u /* caution */,
                    (uint16_t)(g->drapeaux_qualite | AIRC_Q_FIX_DEGRADE),
                    (int32_t)g->nb_satellites, 0 /* 0 = degradation */,
                    (int32_t)r->satellites_min);
        } else if (t == DET_RETOUR) {
            /* Le retablissement est annonce lui aussi : un mode degrade qui
             * s'arrete sans le dire laisse le PC dans le doute (CDC ENF-306). */
            emettre(d, g->horodatage_us, (uint8_t)AIRC_EVT_FIX_PERDU, 0u /* info */,
                    g->drapeaux_qualite,
                    (int32_t)g->nb_satellites, 1 /* 1 = retablissement */,
                    (int32_t)r->satellites_min);
        }
    }

    /* --- FRANCHISSEMENTS DE LIGNE — CDC EF-906 ---------------------------- */
    int32_t d_depart = 0, s_depart = 0, d_arrivee = 0, s_arrivee = 0;
    const bool terrain_utilisable = d->terrain.charge;

    if (terrain_utilisable) {
        if (d->terrain.depart.definie) {
            distance_a_la_ligne(&d->terrain.depart, g->latitude_udeg, g->longitude_udeg,
                                &d_depart, &s_depart);
        }
        if (d->terrain.arrivee.definie) {
            distance_a_la_ligne(&d->terrain.arrivee, g->latitude_udeg, g->longitude_udeg,
                                &d_arrivee, &s_arrivee);
        }
    }

    if (terrain_utilisable && d->distances_precedentes_valides && (actif & DET_ACT_RUN)) {
        if (!d->run_en_cours
            && franchissement(&d->terrain.depart, d->distance_depart_precedente_mm,
                              d_depart, d->abscisse_depart_precedente_mm, s_depart)) {
            const uint64_t t = instant_franchissement(d->t_gnss_precedent_us,
                                                      g->horodatage_us,
                                                      d->distance_depart_precedente_mm,
                                                      d_depart);
            d->run_en_cours = true;
            /* `seuil` = DET_DECLENCHEUR_LIGNE dit explicitement que ce debut
             * de run vient de la geometrie declaree, et non d'un seuil
             * dynamique. Les deux sources ne se datent pas de la meme facon :
             * il faut pouvoir les distinguer a l'analyse. */
            emettre(d, t, (uint8_t)AIRC_EVT_DEBUT_RUN, 0u /* info */,
                    g->drapeaux_qualite,
                    d->accel_long_mg, g->vitesse_sol_mms, DET_DECLENCHEUR_LIGNE);
        }

        if (d->run_en_cours
            && franchissement(&d->terrain.arrivee, d->distance_arrivee_precedente_mm,
                              d_arrivee, d->abscisse_arrivee_precedente_mm, s_arrivee)) {
            const uint64_t t = instant_franchissement(d->t_gnss_precedent_us,
                                                      g->horodatage_us,
                                                      d->distance_arrivee_precedente_mm,
                                                      d_arrivee);
            d->run_en_cours = false;
            d->arret_amorce = false;
            emettre(d, t, (uint8_t)AIRC_EVT_FIN_RUN, 0u /* info */,
                    g->drapeaux_qualite,
                    g->vitesse_sol_mms, 0, DET_DECLENCHEUR_LIGNE);
        }
    }

    d->distance_depart_precedente_mm  = d_depart;
    d->distance_arrivee_precedente_mm = d_arrivee;
    d->abscisse_depart_precedente_mm  = s_depart;
    d->abscisse_arrivee_precedente_mm = s_arrivee;
    d->distances_precedentes_valides  = terrain_utilisable;
    d->t_gnss_precedent_us            = g->horodatage_us;

    /* --- FIN DE RUN sur seuil dynamique — CDC EF-204 ---------------------- */
    if ((actif & DET_ACT_RUN) && d->run_en_cours) {
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_fin_vitesse,
                                                      g->vitesse_sol_mms);
        if (!d->det_fin_vitesse.actif && d->det_fin_vitesse.compteur == 1u) {
            d->t_debut_arret_us = g->horodatage_us;
            d->arret_amorce = true;
        }
        if (t == DET_ACTIVATION) {
            const uint64_t t0 = d->arret_amorce ? d->t_debut_arret_us : g->horodatage_us;
            d->run_en_cours = false;
            d->arret_amorce = false;
            /* L'instant publie est celui ou la vitesse est passee sous le
             * seuil, pas celui ou les 3 s de confirmation se sont ecoulees. */
            emettre(d, t0, (uint8_t)AIRC_EVT_FIN_RUN, 0u /* info */,
                    g->drapeaux_qualite,
                    g->vitesse_sol_mms,
                    borner_int32((int64_t)(ecoule_us(g->horodatage_us, t0) / 1000u)),
                    r->seuil_fin_vitesse_mms);
        }
    }
}

/* ===========================================================================
 *  12. DEFAUTS SYSTEME — CDC EF-406
 * ========================================================================= */

void detections_maj_systeme(Detections *d, uint64_t horodatage_us,
                            const EtatMateriel *m)
{
    if (d == NULL || m == NULL || !d->reglages_valides) return;
    if ((masque_actif(d) & DET_ACT_SYSTEME) == 0u) return;

    const DetectionsReglages *r = &d->reglages;

    /* Une entree par cause : condition (booleenne), valeur mesuree, seuil,
     * gravite. Tout est dans ce tableau — ajouter une cause, c'est ajouter une
     * ligne, jamais toucher a la logique. */
    struct Cause {
        uint16_t bit;
        bool     presente;
        int32_t  valeur;
        int32_t  seuil;
        uint8_t  gravite;
    };

    const struct Cause causes[DET_NB_DEFAUTS] = {
        { DET_DEF_SD_ABSENTE,   !m->sd_presente,
          0, 0, 2u },
        { DET_DEF_SD_SATUREE,   (m->sd_remplissage_pct >= r->seuil_sd_pct),
          (int32_t)m->sd_remplissage_pct, (int32_t)r->seuil_sd_pct, 2u },
        { DET_DEF_SOUS_TENSION, (m->tension_valide && m->tension_mv <= r->seuil_tension_basse_mv),
          (int32_t)m->tension_mv, (int32_t)r->seuil_tension_basse_mv, 3u },
        /* ⚠️ « capteur muet » couvre aussi le capteur qui PARLE MAIS DELIRE.
         * Une batterie presente dont la tension lue est hors de toute plage
         * physique (255 mV le 2 septembre 2026) n'est pas une batterie faible :
         * c'est une mesure absente qui se fait passer pour une mesure. La
         * signaler ici, et non en SOUS_TENSION, evite de traiter une panne de
         * capteur comme un probleme d'energie — deux causes, deux remedes. */
        { DET_DEF_CAPTEUR_MUET,
          (m->sources_muettes != 0u || m->mesure_energie_absurde),
          (int32_t)m->sources_muettes, 0, 3u },
        /* ⚠️ « TAMPON SATURE » N'A DE SENS QUE PENDANT UN RUN — corrige le
         * 2 septembre 2026. La condition etait le seul remplissage, sans
         * regarder si quelqu'un etait cense ECOULER ce tampon.
         *
         * Or le tampon est un ANNEAU DE PRE-DECLENCHEMENT (EF-203) : au stand,
         * sans run ouvert, il se remplit puis tourne en ecrasant le plus
         * ancien. C'est sa fonction, pas une panne. Mesure : au stand il
         * franchissait 80 % apres ~12 minutes, avec `perdus = 0` tout du long,
         * et levait une alarme permanente que rien ne pouvait faire retomber.
         *
         * ⚠️ Une alarme qui se declenche sur un fonctionnement nominal est une
         * alarme qu'on apprend a ignorer — et le jour ou le tampon sature
         * VRAIMENT, pendant un run, personne ne la regarde plus. C'est le meme
         * defaut que le « DEFAUT SYS » anonyme corrige la veille : le cout
         * n'est pas le faux positif, c'est la perte de credit du signal.
         *
         * La saturation reelle reste couverte, et deux fois plutot qu'une :
         * ici pendant un run, et par le compteur d'echantillons perdus du
         * tampon (ENF-306), qui lui compte la perte AVEREE. */
        { DET_DEF_TAMPON_SATURE,
          (m->run_ouvert && m->tampon_remplissage_pct >= r->seuil_tampon_pct),
          (int32_t)m->tampon_remplissage_pct, (int32_t)r->seuil_tampon_pct, 2u },
        { DET_DEF_AUTONOMIE_BASSE,
          (m->autonomie_valide && m->autonomie_pct < r->seuil_autonomie_pct),
          (int32_t)m->autonomie_pct, (int32_t)r->seuil_autonomie_pct, 2u },
        /* ⚠️ « autonomie inconnue » est un DEFAUT a part entiere, distinct de
         * « autonomie basse ». Ne pas savoir n'est pas la meme chose que savoir
         * que c'est bas — et taire l'ignorance serait la faire passer pour une
         * mesure (CDC ENF-306). */
        /* ⚠️ « INCONNUE » ET « SANS OBJET » NE SE SIGNALENT PAS PAREIL —
         * corrige le 2 septembre 2026.
         *
         * Ce defaut disait une chose juste et utile : ne pas savoir n'est pas
         * la meme chose que savoir que c'est bas, et taire l'ignorance la
         * ferait passer pour une mesure. Mais il ne distinguait pas le cas ou
         * il n'y a RIEN A ESTIMER. Sur banc, alimente en USB et sans batterie,
         * il levait une alarme permanente que rien ne pouvait faire retomber —
         * la quatrieme fausse alarme de la journee, apres « TAMPON SATURE »,
         * « DEFAUT SYS » anonyme et les detentions de demarrage.
         *
         * L'AXP2101 sait si une batterie est la : c'est un bit de registre
         * d'etat, un FAIT lu. Sans batterie, l'autonomie n'est pas inconnue,
         * elle est sans objet, et se taire est alors la bonne reponse.
         *
         * ⚠️ ET DES QU'UNE BATTERIE EST PRESENTE, LE DEFAUT REVIENT INTACT :
         * c'est precisement le cas ou ne pas savoir compte, parce qu'on roule
         * sur une reserve dont on ignore le fond. */
        { DET_DEF_AUTONOMIE_INCONNUE,
          (m->batterie_presente && !m->autonomie_valide),
          0, 0, 1u },
        /* Le « != 0 » n'est pas une precaution de style : sans lui, le defaut
           serait leve pendant la seconde qui suit l'allumage, avant que la
           premiere mesure de cadence n'existe. Un defaut qui crie avant de
           savoir est un defaut qu'on apprend a ignorer. */
        { DET_DEF_CADENCE_DEGRADEE,
          (m->cadence_effective_pm != 0u
           && m->cadence_effective_pm < r->seuil_cadence_pm),
          (int32_t)m->cadence_effective_pm, (int32_t)r->seuil_cadence_pm, 2u },
        { DET_DEF_CHARGE_CPU,   (m->charge_cpu_pct > r->seuil_charge_cpu_pct),
          (int32_t)m->charge_cpu_pct, (int32_t)r->seuil_charge_cpu_pct, 1u }
    };

    for (unsigned i = 0; i < DET_NB_DEFAUTS; ++i) {
        const TransitionSeuil t = detecteur_seuil_maj(&d->det_defaut[i],
                                                      causes[i].presente ? 1 : 0);
        if (t == DET_ACTIVATION) {
            emettre(d, horodatage_us, (uint8_t)AIRC_EVT_DEFAUT_SYS, causes[i].gravite,
                    (uint16_t)((causes[i].bit == DET_DEF_CAPTEUR_MUET)
                               ? AIRC_Q_SOURCE_ABSENTE : AIRC_Q_OK),
                    (int32_t)causes[i].bit, causes[i].valeur, causes[i].seuil);
        } else if (t == DET_RETOUR) {
            emettre(d, horodatage_us, (uint8_t)AIRC_EVT_DEFAUT_SYS, 0u /* info */,
                    AIRC_Q_OK,
                    (int32_t)causes[i].bit, causes[i].valeur, causes[i].seuil);
        }
    }
}
