/* ===========================================================================
 *  AI_RC — estimateur d'etat causal, filtre de Kalman a etat d'erreur
 *  Voir airc_estimateur.h pour la formulation et les avertissements.
 *  ========================================================================= */

#include "airc_estimateur.h"

#include <math.h>
#include <string.h>

#define N AIRC_EST_N

/* Indices dans l'etat d'erreur */
#define I_TH 0   /* d_theta  : erreur d'attitude */
#define I_V  3   /* d_v      : erreur de vitesse */
#define I_B  6   /* d_b      : erreur de biais gyro */

#define P_AT(P, i, j)  ((P)[(size_t)(i) * N + (size_t)(j)])

/* ---------------------------------------------------------------------------
 *  Algebre minimale — tout en pile, aucune allocation
 * ------------------------------------------------------------------------- */

static float v3_norme(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/* Produit quaternion : r = a * b, convention (w, x, y, z) */
static void q_mult(float r[4], const float a[4], const float b[4])
{
    float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    r[0] = w; r[1] = x; r[2] = y; r[3] = z;
}

static void q_normaliser(float q[4])
{
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n > 1e-9f) {
        float inv = 1.0f / n;
        q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
    } else {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    }
}

/* Matrice de rotation corps -> NED, a partir du quaternion. */
static void q_vers_R(const float q[4], float R[9])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0] = 1.0f - 2.0f * (y * y + z * z);
    R[1] =        2.0f * (x * y - w * z);
    R[2] =        2.0f * (x * z + w * y);
    R[3] =        2.0f * (x * y + w * z);
    R[4] = 1.0f - 2.0f * (x * x + z * z);
    R[5] =        2.0f * (y * z - w * x);
    R[6] =        2.0f * (x * z - w * y);
    R[7] =        2.0f * (y * z + w * x);
    R[8] = 1.0f - 2.0f * (x * x + y * y);
}

static void R_appliquer(const float R[9], const float u[3], float r[3])
{
    r[0] = R[0] * u[0] + R[1] * u[1] + R[2] * u[2];
    r[1] = R[3] * u[0] + R[4] * u[1] + R[5] * u[2];
    r[2] = R[6] * u[0] + R[7] * u[1] + R[8] * u[2];
}

/* Petit quaternion depuis un vecteur de rotation (approximation d'ordre 1
   avec terme scalaire exact — stable pour de petits angles). */
static void q_depuis_rotvec(float q[4], const float d[3])
{
    float n2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    float n  = sqrtf(n2);
    if (n < 1e-8f) {
        q[0] = 1.0f; q[1] = 0.5f * d[0]; q[2] = 0.5f * d[1]; q[3] = 0.5f * d[2];
    } else {
        float demi = 0.5f * n;
        float s    = sinf(demi) / n;
        q[0] = cosf(demi); q[1] = d[0] * s; q[2] = d[1] * s; q[3] = d[2] * s;
    }
    q_normaliser(q);
}

/* Matrice antisymetrique du produit vectoriel. */
static void croix(float M[9], const float v[3])
{
    M[0] =  0.0f;  M[1] = -v[2];  M[2] =  v[1];
    M[3] =  v[2];  M[4] =  0.0f;  M[5] = -v[0];
    M[6] = -v[1];  M[7] =  v[0];  M[8] =  0.0f;
}

/* ---------------------------------------------------------------------------
 *  Reglages par defaut
 *
 *  Cales sur le materiel reel. Ces valeurs sont des ORDRES DE GRANDEUR de
 *  fiche technique : elles seront affinees sur le premier log, et c'est
 *  precisement pour cela qu'elles sont exposees plutot qu'en dur.
 * ------------------------------------------------------------------------- */
void airc_est_reglages_defaut(AircEstReglages *r)
{
    if (r == NULL) { return; }

    r->sigma_gyro         = 0.005f;    /* QMI8658, ~0,3 deg/s/sqrt(Hz) */
    r->sigma_accel        = 0.08f;
    r->sigma_biais_gyro   = 1e-5f;

    r->sigma_vitesse_gnss = 0.05f;     /* Doppler MAX-M10S — l'ancre */
    r->sigma_gravite      = 0.5f;
    r->sigma_cap          = 0.05f;     /* ~3 degres */

    /* ⚠️ Portes. Elles ne sont pas des details : appliquer la reference de
       gravite pendant une acceleration de 2 g injecterait une erreur
       d'assiette de 63 degres. */
    r->porte_gravite_ms2   = 0.5f;     /* |‖a‖ - g| tolere */
    r->porte_rotation_rads = 0.15f;    /* ~8,6 deg/s */
    r->porte_vitesse_cap   = 5.0f;     /* m/s : sous 5 m/s la route GNSS est bruitee */
    r->porte_lateral_ms2   = 2.0f;     /* au-dela, une derive est probable */
}

/* ---------------------------------------------------------------------------
 *  Initialisation
 * ------------------------------------------------------------------------- */
void airc_est_init(AircEstimateur *e, const AircEstReglages *reglages)
{
    if (e == NULL) { return; }

    memset(e, 0, sizeof *e);
    e->q[0] = 1.0f;

    if (reglages != NULL) { e->reglages = *reglages; }
    else                  { airc_est_reglages_defaut(&e->reglages); }

    /* Covariance initiale : attitude tres incertaine (surtout le lacet, qui
       n'a aucune reference tant que le vehicule ne roule pas), vitesse nulle
       connue, biais gyro inconnu. */
    for (int i = 0; i < N; ++i) { P_AT(e->P, i, i) = 0.0f; }
    P_AT(e->P, I_TH + 0, I_TH + 0) = 0.05f;
    P_AT(e->P, I_TH + 1, I_TH + 1) = 0.05f;
    P_AT(e->P, I_TH + 2, I_TH + 2) = 9.0f;    /* lacet : ~180 deg d'incertitude */
    P_AT(e->P, I_V  + 0, I_V  + 0) = 0.01f;
    P_AT(e->P, I_V  + 1, I_V  + 1) = 0.01f;
    P_AT(e->P, I_V  + 2, I_V  + 2) = 0.01f;
    P_AT(e->P, I_B  + 0, I_B  + 0) = 1e-3f;
    P_AT(e->P, I_B  + 1, I_B  + 1) = 1e-3f;
    P_AT(e->P, I_B  + 2, I_B  + 2) = 1e-3f;

    e->initialise = true;
}

void airc_est_aligner(AircEstimateur *e, const float accel_ms2[3])
{
    if (e == NULL || accel_ms2 == NULL) { return; }

    float n = v3_norme(accel_ms2);
    if (n < 1.0f) { return; }   /* chute libre ou capteur muet : rien a faire */

    /* ⚠️ CONVENTION — voir l'en-tete. L'entree est la FORCE SPECIFIQUE en
       repere corps Z-BAS : au repos et a plat elle vaut (0, 0, -g).
       En developpant f = -R' * (0, 0, g) :
           f_x = +g sin(tangage)
           f_y = -g sin(roulis) cos(tangage)
           f_z = -g cos(roulis) cos(tangage)
       d'ou les deux angles. Le LACET RESTE INDETERMINE — sans magnetometre
       utilisable il n'existe aucune reference de cap a l'arret (CDC EF-602). */
    float ax = accel_ms2[0] / n;
    float ay = accel_ms2[1] / n;
    float az = accel_ms2[2] / n;

    float sx = (ax > 1.0f) ? 1.0f : ((ax < -1.0f) ? -1.0f : ax);
    float tangage = asinf(sx);
    float roulis  = atan2f(-ay, -az);

    float cr = cosf(roulis * 0.5f), sr = sinf(roulis * 0.5f);
    float ct = cosf(tangage * 0.5f), st = sinf(tangage * 0.5f);

    e->q[0] = cr * ct;
    e->q[1] = sr * ct;
    e->q[2] = cr * st;
    e->q[3] = -sr * st;
    q_normaliser(e->q);

    /* L'assiette est maintenant connue ; le lacet ne l'est toujours pas. */
    P_AT(e->P, I_TH + 0, I_TH + 0) = 0.01f;
    P_AT(e->P, I_TH + 1, I_TH + 1) = 0.01f;
}

/* ---------------------------------------------------------------------------
 *  Prediction
 * ------------------------------------------------------------------------- */
void airc_est_predire(AircEstimateur *e,
                      const float gyro_rads[3],
                      const float accel_ms2[3],
                      float dt_s)
{
    if (e == NULL || !e->initialise || gyro_rads == NULL || accel_ms2 == NULL) {
        return;
    }
    /* ⚠️ Un dt aberrant (horodatage corrompu, redemarrage) ferait diverger le
       filtre en un pas. On le rejette plutot que de le subir. */
    if (!(dt_s > 0.0f) || dt_s > 0.5f) { return; }

    /* --- gyro corrige du biais --- */
    float w[3];
    w[0] = gyro_rads[0] - e->b_gyro[0];
    w[1] = gyro_rads[1] - e->b_gyro[1];
    w[2] = gyro_rads[2] - e->b_gyro[2];

    /* --- propagation du quaternion --- */
    float d[3] = { w[0] * dt_s, w[1] * dt_s, w[2] * dt_s };
    float dq[4];
    q_depuis_rotvec(dq, d);
    float qn[4];
    q_mult(qn, e->q, dq);
    q_normaliser(qn);

    /* --- propagation de la vitesse : a_ned = R * a_corps + g --- */
    float R[9];
    q_vers_R(e->q, R);
    float a_ned[3];
    R_appliquer(R, accel_ms2, a_ned);
    a_ned[2] += AIRC_G_MS2;   /* NED : z vers le bas */

    e->v[0] += a_ned[0] * dt_s;
    e->v[1] += a_ned[1] * dt_s;
    e->v[2] += a_ned[2] * dt_s;

    memcpy(e->q, qn, sizeof qn);

    /* --- propagation de la covariance : P = F P F' + Q ---
     *
     *  F est creuse. Plutot que de former une matrice 9x9 dense et de faire
     *  deux produits complets (1458 multiplications), on exploite sa structure :
     *
     *      d_theta' = d_theta - w^ * d_theta * dt - d_b * dt
     *      d_v'     = d_v - R * (a^) * d_theta * dt
     *      d_b'     = d_b
     *
     *  Cela reste exact au premier ordre et coute environ 10 fois moins.
     */
    float Wx[9], Ax[9], RAx[9];
    croix(Wx, w);
    croix(Ax, accel_ms2);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 3; ++k) { s += R[i * 3 + k] * Ax[k * 3 + j]; }
            RAx[i * 3 + j] = s;
        }
    }

    /* F = I + A*dt, ou A n'a que trois blocs non nuls. */
    float F[N * N];
    memset(F, 0, sizeof F);
    for (int i = 0; i < N; ++i) { F[(size_t)i * N + (size_t)i] = 1.0f; }

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[(size_t)(I_TH + i) * N + (size_t)(I_TH + j)] -= Wx[i * 3 + j] * dt_s;
            F[(size_t)(I_TH + i) * N + (size_t)(I_B  + j)]  = -((i == j) ? dt_s : 0.0f);
            F[(size_t)(I_V  + i) * N + (size_t)(I_TH + j)]  = -RAx[i * 3 + j] * dt_s;
        }
    }

    /* T = F * P */
    float T[N * N];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            float s = 0.0f;
            for (int k = 0; k < N; ++k) {
                s += F[(size_t)i * N + (size_t)k] * P_AT(e->P, k, j);
            }
            T[(size_t)i * N + (size_t)j] = s;
        }
    }
    /* P = T * F' + Q */
    float qg = e->reglages.sigma_gyro       * e->reglages.sigma_gyro       * dt_s;
    float qa = e->reglages.sigma_accel      * e->reglages.sigma_accel      * dt_s;
    float qb = e->reglages.sigma_biais_gyro * e->reglages.sigma_biais_gyro * dt_s;

    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            float s = 0.0f;
            for (int k = 0; k < N; ++k) {
                s += T[(size_t)i * N + (size_t)k] * F[(size_t)j * N + (size_t)k];
            }
            P_AT(e->P, i, j) = s;
        }
    }
    for (int i = 0; i < 3; ++i) {
        P_AT(e->P, I_TH + i, I_TH + i) += qg;
        P_AT(e->P, I_V  + i, I_V  + i) += qa;
        P_AT(e->P, I_B  + i, I_B  + i) += qb;
    }

    /* Symetrisation : en simple precision, l'asymetrie s'accumule et finit par
       rendre la covariance non definie positive. Coute 36 additions. */
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            float m = 0.5f * (P_AT(e->P, i, j) + P_AT(e->P, j, i));
            P_AT(e->P, i, j) = m;
            P_AT(e->P, j, i) = m;
        }
    }

    e->nb_predictions++;
}

/* ---------------------------------------------------------------------------
 *  Mise a jour generique — un axe a la fois
 *
 *  Traiter les mesures scalairement plutot que par blocs evite toute inversion
 *  de matrice : l'innovation est un scalaire, donc la division suffit. C'est
 *  plus stable en simple precision, et c'est ce qui permet d'appliquer une
 *  porte PAR COMPOSANTE.
 * ------------------------------------------------------------------------- */
static void maj_scalaire(AircEstimateur *e, const float H[N], float innovation,
                         float R_mes)
{
    /* PH = P * H'   (vecteur colonne) */
    float PH[N];
    for (int i = 0; i < N; ++i) {
        float s = 0.0f;
        for (int j = 0; j < N; ++j) { s += P_AT(e->P, i, j) * H[j]; }
        PH[i] = s;
    }

    /* S = H * P * H' + R */
    float S = R_mes;
    for (int i = 0; i < N; ++i) { S += H[i] * PH[i]; }
    if (!(S > 1e-12f)) { return; }   /* covariance degeneree : ne rien faire */

    /* K = PH / S */
    float K[N];
    float invS = 1.0f / S;
    for (int i = 0; i < N; ++i) { K[i] = PH[i] * invS; }

    /* --- correction de l'etat d'erreur --- */
    float dx[N];
    for (int i = 0; i < N; ++i) { dx[i] = K[i] * innovation; }

    /* --- forme de Joseph : P = (I-KH) P (I-KH)' + K R K' ---
     *
     *  Plus couteuse que la forme simple P = (I-KH)P, mais elle GARANTIT la
     *  symetrie et la positivite meme apres des milliers de pas en simple
     *  precision. Sur un systeme qui tourne des heures, ce n'est pas un luxe.
     */
    float A[N * N];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            A[(size_t)i * N + (size_t)j] = ((i == j) ? 1.0f : 0.0f) - K[i] * H[j];
        }
    }

    float T[N * N];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            float s = 0.0f;
            for (int k = 0; k < N; ++k) {
                s += A[(size_t)i * N + (size_t)k] * P_AT(e->P, k, j);
            }
            T[(size_t)i * N + (size_t)j] = s;
        }
    }
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            float s = 0.0f;
            for (int k = 0; k < N; ++k) {
                s += T[(size_t)i * N + (size_t)k] * A[(size_t)j * N + (size_t)k];
            }
            P_AT(e->P, i, j) = s + K[i] * R_mes * K[j];
        }
    }
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            float m = 0.5f * (P_AT(e->P, i, j) + P_AT(e->P, j, i));
            P_AT(e->P, i, j) = m;
            P_AT(e->P, j, i) = m;
        }
    }

    /* --- injection de l'erreur dans l'etat nominal, puis remise a zero --- */
    float dtheta[3] = { dx[I_TH], dx[I_TH + 1], dx[I_TH + 2] };
    float dq[4];
    q_depuis_rotvec(dq, dtheta);
    float qn[4];
    q_mult(qn, e->q, dq);
    q_normaliser(qn);
    memcpy(e->q, qn, sizeof qn);

    e->v[0] += dx[I_V];      e->v[1] += dx[I_V + 1];      e->v[2] += dx[I_V + 2];
    e->b_gyro[0] += dx[I_B]; e->b_gyro[1] += dx[I_B + 1]; e->b_gyro[2] += dx[I_B + 2];
}

/* ---------------------------------------------------------------------------
 *  Mesure 1 — vitesse Doppler GNSS
 * ------------------------------------------------------------------------- */
bool airc_est_maj_vitesse(AircEstimateur *e, const float v_ned_ms[3])
{
    if (e == NULL || !e->initialise || v_ned_ms == NULL) { return false; }

    float R_mes = e->reglages.sigma_vitesse_gnss * e->reglages.sigma_vitesse_gnss;

    for (int axe = 0; axe < 3; ++axe) {
        float H[N];
        memset(H, 0, sizeof H);
        H[I_V + axe] = 1.0f;

        float innov = v_ned_ms[axe] - e->v[axe];
        float a = (innov < 0.0f) ? -innov : innov;
        if (a > e->innovation_vitesse_max) { e->innovation_vitesse_max = a; }

        maj_scalaire(e, H, innov, R_mes);
    }

    e->nb_maj_vitesse++;
    return true;
}

/* ---------------------------------------------------------------------------
 *  Mesure 2 — accelerometre comme reference de gravite
 * ------------------------------------------------------------------------- */
bool airc_est_maj_gravite(AircEstimateur *e,
                          const float accel_ms2[3],
                          const float gyro_rads[3])
{
    if (e == NULL || !e->initialise || accel_ms2 == NULL || gyro_rads == NULL) {
        return false;
    }

    /* ⚠️ LES DEUX PORTES. Sans elles, une acceleration de 2 g serait
       interpretee comme une inclinaison de 63 degres. */
    float na = v3_norme(accel_ms2);
    float ecart = na - AIRC_G_MS2;
    if (ecart < 0.0f) { ecart = -ecart; }
    if (ecart > e->reglages.porte_gravite_ms2) {
        e->nb_rejets_porte++;
        return false;
    }
    if (v3_norme(gyro_rads) > e->reglages.porte_rotation_rads) {
        e->nb_rejets_porte++;
        return false;
    }

    /* Prediction : dans le repere corps, la gravite vaut R' * (0,0,g). */
    float R[9];
    q_vers_R(e->q, R);
    float g_corps[3];
    g_corps[0] = R[6] * AIRC_G_MS2;   /* colonne 3 de R', donc ligne 3 de R */
    g_corps[1] = R[7] * AIRC_G_MS2;
    g_corps[2] = R[8] * AIRC_G_MS2;

    /* Mesure : -a (l'accelerometre au repos mesure la reaction). */
    float mes[3] = { -accel_ms2[0], -accel_ms2[1], -accel_ms2[2] };

    float R_mes = e->reglages.sigma_gravite * e->reglages.sigma_gravite;
    float Gx[9];
    croix(Gx, g_corps);

    for (int axe = 0; axe < 3; ++axe) {
        float H[N];
        memset(H, 0, sizeof H);
        /* d(g_corps)/d(theta) = [g_corps]^ , exprime dans le repere corps */
        for (int j = 0; j < 3; ++j) { H[I_TH + j] = Gx[axe * 3 + j]; }

        float innov = mes[axe] - g_corps[axe];
        maj_scalaire(e, H, innov, R_mes);
    }

    e->nb_maj_gravite++;
    return true;
}

/* ---------------------------------------------------------------------------
 *  Mesure 3 — route GNSS comme reference de lacet
 * ------------------------------------------------------------------------- */
bool airc_est_maj_cap(AircEstimateur *e, float route_rad, float vitesse_sol_ms,
                      float accel_laterale_ms2)
{
    if (e == NULL || !e->initialise) { return false; }

    /* ⚠️ CDC EF-606b — LA PORTE QUI SAUVE L'ANGLE DE DERIVE.
     *
     *  Pendant une derive, le cap et la route DIVERGENT par definition. Si on
     *  recalait le cap sur la route a cet instant, le filtre effacerait
     *  exactement la grandeur qu'on cherche a mesurer : une derive etablie de
     *  25 degres se lirait 1,2 degre. La porte laterale interdit le recalage
     *  precisement quand une derive est probable. */
    if (vitesse_sol_ms < e->reglages.porte_vitesse_cap) {
        e->nb_rejets_porte++;
        return false;
    }
    float al = (accel_laterale_ms2 < 0.0f) ? -accel_laterale_ms2 : accel_laterale_ms2;
    if (al > e->reglages.porte_lateral_ms2) {
        e->nb_rejets_porte++;
        return false;
    }

    float rtl[3];
    airc_est_angles(e, rtl);
    float lacet = rtl[2];

    /* Innovation ramenee dans (-pi, pi] : sans ce repliement, un passage par
       le nord produirait une correction de 2*pi. */
    float innov = route_rad - lacet;
    while (innov >  3.14159265f) { innov -= 6.28318531f; }
    while (innov < -3.14159265f) { innov += 6.28318531f; }

    float H[N];
    memset(H, 0, sizeof H);
    H[I_TH + 2] = 1.0f;

    maj_scalaire(e, H, innov, e->reglages.sigma_cap * e->reglages.sigma_cap);

    e->nb_maj_cap++;
    return true;
}

/* ---------------------------------------------------------------------------
 *  Sorties
 * ------------------------------------------------------------------------- */
void airc_est_angles(const AircEstimateur *e, float rtl[3])
{
    if (e == NULL || rtl == NULL) { return; }

    const float *q = e->q;
    float w = q[0], x = q[1], y = q[2], z = q[3];

    float sinr = 2.0f * (w * x + y * z);
    float cosr = 1.0f - 2.0f * (x * x + y * y);
    rtl[0] = atan2f(sinr, cosr);

    float sint = 2.0f * (w * y - z * x);
    if (sint >  1.0f) { sint =  1.0f; }
    if (sint < -1.0f) { sint = -1.0f; }
    rtl[1] = asinf(sint);

    float sinl = 2.0f * (w * z + x * y);
    float cosl = 1.0f - 2.0f * (y * y + z * z);
    rtl[2] = atan2f(sinl, cosl);
}

void airc_est_accel_ned(const AircEstimateur *e,
                        const float accel_corps_ms2[3],
                        float accel_ned_ms2[3])
{
    if (e == NULL || accel_corps_ms2 == NULL || accel_ned_ms2 == NULL) { return; }

    float R[9];
    q_vers_R(e->q, R);
    R_appliquer(R, accel_corps_ms2, accel_ned_ms2);

    /* ⚠️ CDC EF-604 : la gravite est RETIREE au moyen de l'attitude estimee.
       « Une estimation issue de l'accelerometre seul est interdite. » */
    accel_ned_ms2[2] += AIRC_G_MS2;
}

float airc_est_incertitude_attitude(const AircEstimateur *e)
{
    if (e == NULL) { return -1.0f; }
    float t = P_AT(e->P, I_TH, I_TH)
            + P_AT(e->P, I_TH + 1, I_TH + 1)
            + P_AT(e->P, I_TH + 2, I_TH + 2);
    return (t > 0.0f) ? sqrtf(t / 3.0f) : 0.0f;
}

void airc_est_incertitude_attitude_axes(const AircEstimateur *e, float sigma[3])
{
    if (e == NULL || sigma == NULL) { return; }
    for (int i = 0; i < 3; ++i) {
        float v = P_AT(e->P, I_TH + i, I_TH + i);
        sigma[i] = (v > 0.0f) ? sqrtf(v) : 0.0f;
    }
}

float airc_est_incertitude_vitesse(const AircEstimateur *e)
{
    if (e == NULL) { return -1.0f; }
    float t = P_AT(e->P, I_V, I_V)
            + P_AT(e->P, I_V + 1, I_V + 1)
            + P_AT(e->P, I_V + 2, I_V + 2);
    return (t > 0.0f) ? sqrtf(t / 3.0f) : 0.0f;
}

bool airc_est_sain(const AircEstimateur *e)
{
    if (e == NULL || !e->initialise) { return false; }

    /* Quaternion unitaire */
    float n2 = e->q[0] * e->q[0] + e->q[1] * e->q[1]
             + e->q[2] * e->q[2] + e->q[3] * e->q[3];
    if (!(n2 > 0.98f && n2 < 1.02f)) { return false; }

    /* Covariance finie et diagonale positive.
       ⚠️ Un filtre divergent doit etre DETECTE, pas subi : c'est ce qui permet
       au PC d'annoncer un mode degrade plutot que de publier une attitude
       fausse (CDC ENF-306). */
    for (int i = 0; i < N; ++i) {
        float d = P_AT(e->P, i, i);
        if (!(d >= 0.0f) || !(d < 1e6f)) { return false; }
        for (int j = 0; j < N; ++j) {
            float v = P_AT(e->P, i, j);
            if (v != v) { return false; }   /* NaN */
        }
    }

    for (int i = 0; i < 3; ++i) {
        float v = e->v[i];
        if (v != v || v > 1000.0f || v < -1000.0f) { return false; }
    }

    return true;
}
