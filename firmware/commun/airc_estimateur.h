/* ===========================================================================
 *  AI_RC — estimateur d'etat causal
 *
 *  CDC EX-16 — LA SEULE PIECE QUI COUTE AUJOURD'HUI POUR DEMAIN :
 *
 *    « L'estimateur d'etat causal DOIT etre ecrit en C dans commun/, sans
 *      allocation, matrices de taille fixe. Il tourne sur le PC en phase A
 *      (appele via cffi) et LE MEME CODE SE PORTE A BORD EN PHASE C, sans
 *      reecriture. »
 *
 *  Pourquoi : en phase C (aero active) l'estimation doit tourner a bord dans
 *  une boucle a echeance dure. Ecrite en Python, il faudrait tout reecrire —
 *  et reecrire, c'est repartir de zero sur la validation.
 *
 *  Ecrite une fois, en C, partagee :
 *    1. les logs de la phase A VALIDENT l'estimateur de la phase C ;
 *    2. les ecarts bord/PC deviennent impossibles, comme pour le protocole ;
 *    3. la phase C ne coute plus que le cablage et la loi de commande.
 *
 *  ---------------------------------------------------------------------------
 *  FORMULATION : filtre de Kalman a etat d'erreur (ESKF), 9 etats.
 *
 *    Etat nominal   : quaternion (4) · vitesse NED (3) · biais gyro (3)
 *    Etat d'erreur  : d_theta (3) · d_vitesse (3) · d_biais (3)
 *
 *  L'ESKF plutot qu'un EKF direct : l'erreur d'attitude reste petite, donc la
 *  linearisation est valide, et le quaternion nominal ne quitte jamais la
 *  sphere unite. C'est la formulation standard en navigation inertielle, et
 *  c'est celle qui survit a des accelerations de plusieurs g.
 *
 *  MESURES :
 *    1. Vitesse Doppler GNSS (3 axes) — L'ANCRE DU SYSTEME, +/-0,05 m/s
 *    2. Accelerometre comme reference de gravite — UNIQUEMENT en quasi-statique
 *    3. Route GNSS comme reference de lacet — UNIQUEMENT en ligne droite etablie
 *
 *  ⚠️ Les conditions d'application des mesures 2 et 3 ne sont pas des details :
 *     appliquer la reference de gravite pendant une acceleration de 2 g
 *     injecterait une erreur d'assiette de 63 degres.
 *
 *  ---------------------------------------------------------------------------
 *  DISCIPLINE
 *    - `float` et non `double` : le FPU de l'ESP32-S3 est simple precision ;
 *      le double y est emule, donc ~50x plus lent. La simple precision suffit
 *      largement pour une attitude et une vitesse.
 *    - aucune allocation, matrices de taille fixe (CDC ENF-101)
 *    - forme de Joseph pour la mise a jour de covariance : numeriquement
 *      stable, garantit la symetrie et la positivite meme apres des milliers
 *      de pas en simple precision
 *    - aucune fonction trigonometrique dans le chemin rapide
 *  ========================================================================= */

#ifndef AIRC_ESTIMATEUR_H
#define AIRC_ESTIMATEUR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIRC_EST_N       9    /* dimension de l'etat d'erreur */
#define AIRC_G_MS2       9.80665f

/* ---------------------------------------------------------------------------
 *  ⚠️ CONVENTIONS — a lire avant toute utilisation
 *
 *  Une erreur de signe ici ne fait pas planter : elle produit une attitude
 *  plausible et fausse. C'est exactement la classe de defaut que le CDC
 *  cherche a rendre impossible. Les conventions sont donc fixees ici, une
 *  fois, et verifiees par les tests.
 *
 *  REPERES
 *    NED   : x Nord, y Est, z VERS LE BAS. Gravite = (0, 0, +g).
 *    Corps : x avant, y droite, z VERS LE BAS.
 *
 *  ENTREE `accel_ms2` = FORCE SPECIFIQUE, exprimee dans le repere corps.
 *
 *    Au repos et a plat, elle vaut (0, 0, -g), PAS (0, 0, +g).
 *
 *    ⚠️ La plupart des fiches de capteurs MEMS annoncent « +1 g sur Z quand la
 *    puce est a plat, Z vers le haut ». C'est la convention Z-HAUT. Ici le
 *    repere corps est Z-BAS (standard aeronautique, aligne avec le NED). Le
 *    pilote de capteur DOIT donc convertir, et c'est sa responsabilite — pas
 *    celle de ce module.
 *
 *  SORTIE `accel_ned_ms2` = acceleration reelle du vehicule, gravite retiree.
 *    Au repos, elle vaut (0, 0, 0).
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------------------
 *  Reglages — tous exposes, aucun code en dur (CDC EX-11)
 * ------------------------------------------------------------------------- */
typedef struct {
    /* Bruits de processus, en unites physiques par racine de seconde */
    float sigma_gyro;          /* rad/s/sqrt(Hz)  — marche aleatoire d'angle */
    float sigma_accel;         /* m/s2/sqrt(Hz)   — marche aleatoire de vitesse */
    float sigma_biais_gyro;    /* rad/s2/sqrt(Hz) — instabilite de biais */

    /* Bruits de mesure */
    float sigma_vitesse_gnss;  /* m/s   — 0,05 typique en Doppler */
    float sigma_gravite;       /* m/s2  — confiance en la reference de gravite */
    float sigma_cap;           /* rad   — confiance en la route GNSS */

    /* ⚠️ Portes d'application. Voir l'avertissement en tete de fichier. */
    float porte_gravite_ms2;   /* |‖a‖ - g| max pour accepter la gravite */
    float porte_rotation_rads; /* ‖omega‖ max pour accepter la gravite */
    float porte_vitesse_cap;   /* vitesse min pour accepter la route GNSS */
    float porte_lateral_ms2;   /* |a_lat| max pour accepter la route GNSS */
} AircEstReglages;

/* Valeurs par defaut, calees sur le materiel reel (QMI8658, MAX-M10S). */
void airc_est_reglages_defaut(AircEstReglages *r);

/* ---------------------------------------------------------------------------
 *  Etat
 * ------------------------------------------------------------------------- */
typedef struct {
    /* --- etat nominal --- */
    float q[4];                /* quaternion corps -> NED, (w, x, y, z) */
    float v[3];                /* vitesse NED, m/s */
    float b_gyro[3];           /* biais gyro estime, rad/s */

    /* --- covariance de l'etat d'erreur, 9x9, stockee en ligne --- */
    float P[AIRC_EST_N * AIRC_EST_N];

    AircEstReglages reglages;

    /* --- diagnostic — CDC EF-613 : toute grandeur derivee porte sa validite */
    bool     initialise;
    uint32_t nb_predictions;
    uint32_t nb_maj_vitesse;
    uint32_t nb_maj_gravite;
    uint32_t nb_maj_cap;
    uint32_t nb_rejets_porte;  /* mesures ecartees par une porte */
    float    innovation_vitesse_max;  /* suivi de sante du filtre */
} AircEstimateur;

/* ---------------------------------------------------------------------------
 *  Cycle de vie
 * ------------------------------------------------------------------------- */

void airc_est_init(AircEstimateur *e, const AircEstReglages *reglages);

/* Alignement initial a partir d'un accelerometre au repos : donne roulis et
 * tangage. Le lacet reste indetermine — il sera fixe par la premiere route
 * GNSS. C'est correct : sans magnetometre utilisable (CDC EF-602), il n'existe
 * aucune reference de cap absolue a l'arret. */
void airc_est_aligner(AircEstimateur *e, const float accel_ms2[3]);

/* ---------------------------------------------------------------------------
 *  Prediction — appelee a la cadence inertielle
 *
 *  `gyro_rads` et `accel_ms2` sont exprimes dans le repere CORPS.
 *  `dt_s` doit etre > 0 et raisonnable ; un dt aberrant est rejete.
 * ------------------------------------------------------------------------- */
void airc_est_predire(AircEstimateur *e,
                      const float gyro_rads[3],
                      const float accel_ms2[3],
                      float dt_s);

/* ---------------------------------------------------------------------------
 *  Mises a jour
 *
 *  Chacune rend `true` si la mesure a ete appliquee, `false` si elle a ete
 *  ecartee par une porte. ⚠️ Un `false` n'est PAS une erreur : c'est le filtre
 *  qui refuse une mesure dont les hypotheses ne sont pas reunies.
 * ------------------------------------------------------------------------- */

/* Mesure 1 — vitesse Doppler GNSS. L'ancre du systeme. */
bool airc_est_maj_vitesse(AircEstimateur *e, const float v_ned_ms[3]);

/* Mesure 2 — accelerometre comme reference de gravite.
 * ⚠️ N'est appliquee QUE si ‖a‖ ~ g ET la rotation est faible. */
bool airc_est_maj_gravite(AircEstimateur *e,
                          const float accel_ms2[3],
                          const float gyro_rads[3]);

/* Mesure 3 — route GNSS comme reference de lacet.
 * ⚠️ N'est appliquee QUE si la vitesse est suffisante ET l'acceleration
 *    laterale faible — sinon on confondrait une derive avec une erreur de cap,
 *    et le filtre effacerait l'angle de derive au moment ou on en a besoin
 *    (CDC EF-606b). */
bool airc_est_maj_cap(AircEstimateur *e, float route_rad, float vitesse_sol_ms,
                      float accel_laterale_ms2);

/* ---------------------------------------------------------------------------
 *  Sorties
 * ------------------------------------------------------------------------- */

/* Angles de Cardan, en radians. roulis, tangage, lacet. */
void airc_est_angles(const AircEstimateur *e, float rtl[3]);

/* Acceleration exprimee dans le repere NED, gravite RETIREE.
 * C'est la source de D05 et D06 (CDC EF-604) : « une estimation issue de
 * l'accelerometre seul est interdite ». */
void airc_est_accel_ned(const AircEstimateur *e,
                        const float accel_corps_ms2[3],
                        float accel_ned_ms2[3]);

/* Ecart-type d'attitude, en radians — indicateur de validite (CDC EF-613). */
float airc_est_incertitude_attitude(const AircEstimateur *e);

/* Ecart-type PAR AXE : roulis, tangage, lacet.
 *
 * ⚠️ A l'arret, le LACET est reellement INOBSERVABLE : sans magnetometre
 * utilisable (CDC EF-602) et sans route GNSS, aucune mesure ne le contraint.
 * Le filtre doit alors annoncer une incertitude ELEVEE sur cet axe — c'est
 * une propriete correcte, pas un defaut. Moyenner les trois axes masquerait
 * cette information ; le PC doit pouvoir dire « je connais l'assiette, pas le
 * cap » plutot que « je connais mal l'attitude ». */
void airc_est_incertitude_attitude_axes(const AircEstimateur *e, float sigma[3]);

/* Ecart-type de vitesse, en m/s. */
float airc_est_incertitude_vitesse(const AircEstimateur *e);

/* Vrai si le filtre est sain : covariance finie, positive, quaternion unitaire.
 * ⚠️ Un filtre divergent doit etre DETECTE, pas subi. */
bool airc_est_sain(const AircEstimateur *e);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_ESTIMATEUR_H */
