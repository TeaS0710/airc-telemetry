/* ===========================================================================
 *  AI_RC — serialisation et deserialisation des trames
 *
 *  DISCIPLINE DE CE FICHIER :
 *    - aucune allocation                                    (CDC ENF-101)
 *    - aucun cast de pointeur vers un type multi-octets : tout passe par des
 *      lectures octet par octet. Evite l'alignement non defini et le strict
 *      aliasing, et rend le code identique sur ESP32-S3 et sur x86.
 *    - tout acces est borne par un curseur qui refuse de deborder. C'est ce
 *      qui rend le fuzzing (CDC ENF-304) capable de PROUVER quelque chose.
 *    - petit-boutiste sur le fil, explicitement, jamais par memcpy de struct.
 *  ========================================================================= */

#include "airc_trames.h"
#include "airc_crc.h"

#include <string.h>

/* ---------------------------------------------------------------------------
 *  Invariants figes a la compilation — CDC stack.md §4
 *
 *  « Une trame mal dimensionnee ne compile pas. » Ces assertions transforment
 *  des hypotheses implicites du code en erreurs de build.
 * ------------------------------------------------------------------------- */

/* Le champ `longueur` de l'entete est un uint8_t : la charge maximale doit
   couvrir toute sa plage, sinon `airc_encoder_trame` deborderait sur un type
   non structure. */
AIRC_ASSERT_COMPILATION(AIRC_CHARGE_MAX >= 255u, charge_max_couvre_uint8);

/* Un bloc inertiel plein doit tenir dans une charge :
   en-tete de bloc (10) + 3 axes x 2 octets x N echantillons. */
AIRC_ASSERT_COMPILATION(10u + 6u * AIRC_BLOC_ECH_MAX <= AIRC_CHARGE_MAX,
                        bloc_plein_tient_dans_charge);

/* La trame maximale doit rester inferieure a la taille du tampon d'analyse,
   sinon l'analyseur ne pourrait jamais extraire la plus grande trame. */
AIRC_ASSERT_COMPILATION(AIRC_TRAME_MAX
                        == AIRC_ENTETE_TAILLE + AIRC_CHARGE_MAX + AIRC_CRC_TAILLE,
                        trame_max_coherente);

/* ---------------------------------------------------------------------------
 *  Curseurs bornes
 *
 *  Toute ecriture ou lecture hors limite leve le drapeau `erreur` et devient
 *  sans effet. On teste `erreur` UNE FOIS a la fin plutot qu'a chaque champ :
 *  le code reste lisible et il n'existe aucun chemin ou un depassement passe
 *  inapercu.
 * ------------------------------------------------------------------------- */

typedef struct {
    uint8_t *p;
    size_t   taille;
    size_t   pos;
    bool     erreur;
} Ecr;

typedef struct {
    const uint8_t *p;
    size_t         taille;
    size_t         pos;
    bool           erreur;
} Lec;

static void ecr_init(Ecr *c, uint8_t *p, size_t taille)
{
    c->p = p; c->taille = taille; c->pos = 0; c->erreur = (p == NULL);
}

static void ecr_u8(Ecr *c, uint8_t v)
{
    if (c->erreur || c->pos + 1u > c->taille) { c->erreur = true; return; }
    c->p[c->pos++] = v;
}

static void ecr_u16(Ecr *c, uint16_t v)
{
    ecr_u8(c, (uint8_t)(v & 0xFFu));
    ecr_u8(c, (uint8_t)((v >> 8) & 0xFFu));
}

static void ecr_u32(Ecr *c, uint32_t v)
{
    ecr_u16(c, (uint16_t)(v & 0xFFFFu));
    ecr_u16(c, (uint16_t)((v >> 16) & 0xFFFFu));
}

static void ecr_u64(Ecr *c, uint64_t v)
{
    ecr_u32(c, (uint32_t)(v & 0xFFFFFFFFu));
    ecr_u32(c, (uint32_t)((v >> 32) & 0xFFFFFFFFu));
}

/* Les entiers signes transitent par leur representation non signee de meme
   largeur : conversion definie dans les deux sens depuis C99. */
static void ecr_i16(Ecr *c, int16_t v) { ecr_u16(c, (uint16_t)v); }
static void ecr_i32(Ecr *c, int32_t v) { ecr_u32(c, (uint32_t)v); }

static void lec_init(Lec *c, const uint8_t *p, size_t taille)
{
    c->p = p; c->taille = taille; c->pos = 0; c->erreur = (p == NULL);
}

static uint8_t lec_u8(Lec *c)
{
    if (c->erreur || c->pos + 1u > c->taille) { c->erreur = true; return 0u; }
    return c->p[c->pos++];
}

static uint16_t lec_u16(Lec *c)
{
    uint16_t bas  = lec_u8(c);
    uint16_t haut = lec_u8(c);
    return (uint16_t)(bas | (uint16_t)(haut << 8));
}

static uint32_t lec_u32(Lec *c)
{
    uint32_t bas  = lec_u16(c);
    uint32_t haut = lec_u16(c);
    return bas | (haut << 16);
}

static uint64_t lec_u64(Lec *c)
{
    uint64_t bas  = lec_u32(c);
    uint64_t haut = lec_u32(c);
    return bas | (haut << 32);
}

static int16_t lec_i16(Lec *c) { return (int16_t)lec_u16(c); }
static int32_t lec_i32(Lec *c) { return (int32_t)lec_u32(c); }

/* ---------------------------------------------------------------------------
 *  Serialisation par type
 * ------------------------------------------------------------------------- */

static void ser_entete(Ecr *c, const AircEnteteRun *v)
{
    ecr_u16(c, v->version_format);
    ecr_u64(c, v->horodatage_utc_us);
    ecr_u32(c, v->horodatage_rtc_s);
    ecr_u32(c, v->version_firmware);
    ecr_u32(c, v->crc_config);
    ecr_u32(c, v->crc_terrain);
    ecr_u8 (c, v->profil_vehicule);
    ecr_u8 (c, v->mode_log);
    ecr_u8 (c, v->mode_radio);
    ecr_u8 (c, v->modele_dyn_gnss_confirme);
    ecr_u16(c, v->cadence_accel_hz);
    ecr_u16(c, v->cadence_gyro_hz);
    ecr_u16(c, v->cadence_magneto_hz);
    ecr_u16(c, v->cadence_gnss_hz);
    ecr_u16(c, v->cadence_baro_hz);
    ecr_i32(c, v->masse_g);
    ecr_i32(c, v->diametre_pneu_um);
    ecr_i32(c, v->rapport_final_x1000);
    ecr_i32(c, v->pression_depart_pa);
    ecr_i16(c, v->temperature_depart_cdeg);
    ecr_u16(c, v->humidite_depart_pmille);
    ecr_u16(c, v->sources_presentes);
}

static void deser_entete(Lec *c, AircEnteteRun *v)
{
    v->version_format          = lec_u16(c);
    v->horodatage_utc_us       = lec_u64(c);
    v->horodatage_rtc_s        = lec_u32(c);
    v->version_firmware        = lec_u32(c);
    v->crc_config              = lec_u32(c);
    v->crc_terrain             = lec_u32(c);
    v->profil_vehicule         = lec_u8 (c);
    v->mode_log                = lec_u8 (c);
    v->mode_radio              = lec_u8 (c);
    v->modele_dyn_gnss_confirme = lec_u8(c);
    v->cadence_accel_hz        = lec_u16(c);
    v->cadence_gyro_hz         = lec_u16(c);
    v->cadence_magneto_hz      = lec_u16(c);
    v->cadence_gnss_hz         = lec_u16(c);
    v->cadence_baro_hz         = lec_u16(c);
    v->masse_g                 = lec_i32(c);
    v->diametre_pneu_um        = lec_i32(c);
    v->rapport_final_x1000     = lec_i32(c);
    v->pression_depart_pa      = lec_i32(c);
    v->temperature_depart_cdeg = lec_i16(c);
    v->humidite_depart_pmille  = lec_u16(c);
    v->sources_presentes       = lec_u16(c);
}

/* CDC EF-613 — voir airc_trames.h pour le pourquoi de ce type. */
static void ser_incert(Ecr *c, const AircIncert *v)
{
    ecr_u16(c, v->masse_g_pmille);
    ecr_u16(c, v->diametre_pneu_um_pmille);
    ecr_u16(c, v->rapport_final_x1000_pmille);
}

static void deser_incert(Lec *c, AircIncert *v)
{
    v->masse_g_pmille              = lec_u16(c);
    v->diametre_pneu_um_pmille     = lec_u16(c);
    v->rapport_final_x1000_pmille  = lec_u16(c);
}

static void ser_pied(Ecr *c, const AircPiedRun *v)
{
    ecr_u32(c, v->duree_us);
    ecr_u32(c, v->nb_trames_ecrites);
    ecr_u32(c, v->nb_echantillons_perdus);
    ecr_u8 (c, v->fin_normale);
    ecr_u8 (c, 0u); ecr_u8(c, 0u); ecr_u8(c, 0u);
    /* ⚠️ 16 octets. Ne rien ajouter ici : voir la regle d'evolution en tete de
       airc_trames.h. Ce qui doit etre publie en plus va dans AIRC_T_DIAG. */
}

static void deser_pied(Lec *c, AircPiedRun *v)
{
    v->duree_us               = lec_u32(c);
    v->nb_trames_ecrites      = lec_u32(c);
    v->nb_echantillons_perdus = lec_u32(c);
    v->fin_normale            = lec_u8 (c);
    v->reserve[0] = lec_u8(c); v->reserve[1] = lec_u8(c); v->reserve[2] = lec_u8(c);
}

/* Defaut D9 — CDC ENF-306 : les renoncements comptes sortent enfin de la RAM.
 * Type a part (AIRC_T_DIAG), charge a part : le pied de run ne bouge pas, donc
 * les logs anterieurs restent lisibles (EX-02). */
static void ser_diag(Ecr *c, const AircDiag *v)
{
    ecr_u32(c, v->t0_us);
    ecr_u32(c, v->nb_renoncements_spi);
    ecr_u32(c, v->nb_renoncements_wire);
    ecr_u32(c, v->nb_cmd_perdues);
    ecr_u32(c, v->nb_refus_occupation_chaud);
    ecr_u32(c, v->nb_refus_occupation_froid);
    ecr_u32(c, v->nb_reports_evenement);
    ecr_u32(c, v->nb_creneaux_manques);
    ecr_u32(c, v->attente_evenement_max_us);
}

static void deser_diag(Lec *c, AircDiag *v)
{
    v->t0_us                       = lec_u32(c);
    v->nb_renoncements_spi         = lec_u32(c);
    v->nb_renoncements_wire        = lec_u32(c);
    v->nb_cmd_perdues              = lec_u32(c);
    v->nb_refus_occupation_chaud   = lec_u32(c);
    v->nb_refus_occupation_froid   = lec_u32(c);
    v->nb_reports_evenement        = lec_u32(c);
    v->nb_creneaux_manques         = lec_u32(c);
    v->attente_evenement_max_us    = lec_u32(c);
}

static void ser_battement(Ecr *c, const AircBattement *v)
{
    ecr_u64(c, v->horodatage_us);
    ecr_u32(c, v->compteur_accel);
    ecr_u32(c, v->compteur_gyro);
    ecr_u32(c, v->compteur_magneto);
    ecr_u32(c, v->compteur_gnss);
    ecr_u32(c, v->compteur_env);
    ecr_u16(c, v->drapeaux_qualite);
    ecr_u8 (c, v->etat_systeme);
    ecr_u8 (c, v->charge_cpu_pct);
}

static void deser_battement(Lec *c, AircBattement *v)
{
    v->horodatage_us    = lec_u64(c);
    v->compteur_accel   = lec_u32(c);
    v->compteur_gyro    = lec_u32(c);
    v->compteur_magneto = lec_u32(c);
    v->compteur_gnss    = lec_u32(c);
    v->compteur_env     = lec_u32(c);
    v->drapeaux_qualite = lec_u16(c);
    v->etat_systeme     = lec_u8 (c);
    v->charge_cpu_pct   = lec_u8 (c);
}

static void ser_bloc(Ecr *c, const AircBlocInertiel *v)
{
    uint8_t n = v->nb_echantillons;
    if (n > AIRC_BLOC_ECH_MAX) { c->erreur = true; return; }

    ecr_u32(c, v->t0_us);
    ecr_u16(c, v->cadence_hz);
    ecr_u8 (c, n);
    ecr_u8 (c, 0u);
    for (uint8_t i = 0; i < n; ++i) { ecr_i16(c, v->x[i]); }
    for (uint8_t i = 0; i < n; ++i) { ecr_i16(c, v->y[i]); }
    for (uint8_t i = 0; i < n; ++i) { ecr_i16(c, v->z[i]); }
    ecr_u16(c, v->drapeaux_qualite);
}

static void deser_bloc(Lec *c, AircBlocInertiel *v)
{
    v->t0_us           = lec_u32(c);
    v->cadence_hz      = lec_u16(c);
    v->nb_echantillons = lec_u8 (c);
    v->reserve         = lec_u8 (c);

    /* ⚠️ Borne AVANT toute boucle : `nb_echantillons` vient du fil, donc d'une
       source potentiellement hostile. Sans ce test, un octet a 0xFF ecrirait
       255 entrees dans un tableau de 40. */
    if (v->nb_echantillons > AIRC_BLOC_ECH_MAX) {
        c->erreur = true;
        v->nb_echantillons = 0;
        return;
    }

    uint8_t n = v->nb_echantillons;
    for (uint8_t i = 0; i < n; ++i) { v->x[i] = lec_i16(c); }
    for (uint8_t i = 0; i < n; ++i) { v->y[i] = lec_i16(c); }
    for (uint8_t i = 0; i < n; ++i) { v->z[i] = lec_i16(c); }
    v->drapeaux_qualite = lec_u16(c);
}

static void ser_gnss(Ecr *c, const AircGnss *v)
{
    ecr_u32(c, v->t0_us);
    ecr_i32(c, v->latitude_udeg);
    ecr_i32(c, v->longitude_udeg);
    ecr_i32(c, v->altitude_mm);
    ecr_i32(c, v->vitesse_nord_mms);
    ecr_i32(c, v->vitesse_est_mms);
    ecr_i32(c, v->vitesse_bas_mms);
    ecr_u32(c, v->route_mdeg);
    ecr_u16(c, v->precision_horiz_cm);
    ecr_u16(c, v->precision_vit_mms);
    ecr_u8 (c, v->nb_satellites);
    ecr_u8 (c, v->type_fix);
    ecr_u8 (c, v->cn0_moyen_dbhz);
    ecr_u8 (c, 0u);
    ecr_u16(c, v->drapeaux_qualite);
}

static void deser_gnss(Lec *c, AircGnss *v)
{
    v->t0_us              = lec_u32(c);
    v->latitude_udeg      = lec_i32(c);
    v->longitude_udeg     = lec_i32(c);
    v->altitude_mm        = lec_i32(c);
    v->vitesse_nord_mms   = lec_i32(c);
    v->vitesse_est_mms    = lec_i32(c);
    v->vitesse_bas_mms    = lec_i32(c);
    v->route_mdeg         = lec_u32(c);
    v->precision_horiz_cm = lec_u16(c);
    v->precision_vit_mms  = lec_u16(c);
    v->nb_satellites      = lec_u8 (c);
    v->type_fix           = lec_u8 (c);
    v->cn0_moyen_dbhz     = lec_u8 (c);
    v->reserve            = lec_u8 (c);
    v->drapeaux_qualite   = lec_u16(c);
}

static void ser_env(Ecr *c, const AircEnv *v)
{
    ecr_u32(c, v->t0_us);
    ecr_i32(c, v->pression_pa);
    ecr_i16(c, v->temperature_cdeg);
    ecr_u16(c, v->humidite_pmille);
    ecr_u16(c, v->drapeaux_qualite);
    ecr_u16(c, 0u);
}

static void deser_env(Lec *c, AircEnv *v)
{
    v->t0_us            = lec_u32(c);
    v->pression_pa      = lec_i32(c);
    v->temperature_cdeg = lec_i16(c);
    v->humidite_pmille  = lec_u16(c);
    v->drapeaux_qualite = lec_u16(c);
    v->reserve          = lec_u16(c);
}

static void ser_sys(Ecr *c, const AircSys *v)
{
    ecr_u32(c, v->t0_us);
    ecr_u16(c, v->tension_batterie_mv);
    ecr_i16(c, v->courant_batterie_ma);
    ecr_u8 (c, v->etat);
    ecr_u8 (c, v->autonomie_pct);
    ecr_u8 (c, v->remplissage_tampon_pct);
    ecr_u8 (c, v->charge_cpu_pct);
    ecr_u16(c, v->marge_pile_min_pct);
    ecr_u16(c, v->drapeaux_qualite);
}

static void deser_sys(Lec *c, AircSys *v)
{
    v->t0_us                  = lec_u32(c);
    v->tension_batterie_mv    = lec_u16(c);
    v->courant_batterie_ma    = lec_i16(c);
    v->etat                   = lec_u8 (c);
    v->autonomie_pct          = lec_u8 (c);
    v->remplissage_tampon_pct = lec_u8 (c);
    v->charge_cpu_pct         = lec_u8 (c);
    v->marge_pile_min_pct     = lec_u16(c);
    v->drapeaux_qualite       = lec_u16(c);
}

static void ser_evenement(Ecr *c, const AircEvenement *v)
{
    ecr_u32(c, v->t0_us);
    ecr_u8 (c, v->type);
    ecr_u8 (c, v->gravite);
    ecr_u16(c, v->drapeaux_qualite);
    ecr_i32(c, v->valeur_a);
    ecr_i32(c, v->valeur_b);
    ecr_i32(c, v->seuil);
}

static void deser_evenement(Lec *c, AircEvenement *v)
{
    v->t0_us            = lec_u32(c);
    v->type             = lec_u8 (c);
    v->gravite          = lec_u8 (c);
    v->drapeaux_qualite = lec_u16(c);
    v->valeur_a         = lec_i32(c);
    v->valeur_b         = lec_i32(c);
    v->seuil            = lec_i32(c);
}

/* ---------------------------------------------------------------------------
 *  Charges radio condensees — CDC EF-302, EF-304
 *
 *  Meme discipline que le reste du fichier : petit-boutiste explicite, curseur
 *  borne, aucun cast de pointeur. Ces charges voyagent sur un canal radio
 *  bruite ; le deserialiseur est donc traite comme une entree hostile, au meme
 *  titre que l'analyseur en flux.
 * ------------------------------------------------------------------------- */

uint16_t airc_vitesse_mms_vers_cms(int32_t mms, uint16_t *drapeaux)
{
    /* Une norme est positive. Une valeur negative ne peut venir que d'une
       corruption ayant passe le CRC, ou d'un appelant fautif : on ne la
       convertit pas en un grand nombre non signe plausible, on la signale. */
    if (mms < 0) {
        if (drapeaux != NULL) { *drapeaux |= AIRC_Q_HORS_BORNES; }
        return 0u;
    }
    const int32_t cms = mms / 10;
    if (cms > 65535) {
        if (drapeaux != NULL) { *drapeaux |= AIRC_Q_HORS_BORNES; }
        return 65535u;
    }
    return (uint16_t)cms;
}

static void ser_chaud(Ecr *c, const AircChaud *v)
{
    ecr_u32(c, v->t0_us);
    ecr_i32(c, v->latitude_udeg);
    ecr_i32(c, v->longitude_udeg);
    ecr_u16(c, v->vitesse_sol_cms);
    ecr_u16(c, v->drapeaux_qualite);
}

static void deser_chaud(Lec *c, AircChaud *v)
{
    v->t0_us            = lec_u32(c);
    v->latitude_udeg    = lec_i32(c);
    v->longitude_udeg   = lec_i32(c);
    v->vitesse_sol_cms  = lec_u16(c);
    v->drapeaux_qualite = lec_u16(c);
}

static void ser_froid(Ecr *c, const AircFroid *v)
{
    ecr_u32(c, v->t0_us);
    ecr_i32(c, v->latitude_udeg);
    ecr_i32(c, v->longitude_udeg);
    ecr_u16(c, v->tension_batterie_mv);
    ecr_i16(c, v->courant_batterie_ma);
    ecr_u8 (c, v->etat);
    ecr_u8 (c, v->autonomie_pct);
    ecr_u8 (c, v->remplissage_tampon_pct);
    ecr_u8 (c, v->charge_cpu_pct);
    ecr_u8 (c, v->marge_pile_min_pct);
    ecr_u8 (c, v->nb_satellites);
    ecr_u8 (c, v->type_fix);
    ecr_u16(c, v->drapeaux_qualite);
}

static void deser_froid(Lec *c, AircFroid *v)
{
    v->t0_us                  = lec_u32(c);
    v->latitude_udeg          = lec_i32(c);
    v->longitude_udeg         = lec_i32(c);
    v->tension_batterie_mv    = lec_u16(c);
    v->courant_batterie_ma    = lec_i16(c);
    v->etat                   = lec_u8 (c);
    v->autonomie_pct          = lec_u8 (c);
    v->remplissage_tampon_pct = lec_u8 (c);
    v->charge_cpu_pct         = lec_u8 (c);
    v->marge_pile_min_pct     = lec_u8 (c);
    v->nb_satellites          = lec_u8 (c);
    v->type_fix               = lec_u8 (c);
    v->drapeaux_qualite       = lec_u16(c);
}

int airc_serialiser_chaud(const AircChaud *v, uint8_t *sortie, size_t taille_sortie)
{
    Ecr c;
    if (v == NULL || sortie == NULL) { return AIRC_ARGUMENT_INVALIDE; }
    if (taille_sortie < AIRC_CHAUD_TAILLE) { return AIRC_TAMPON_TROP_PETIT; }
    ecr_init(&c, sortie, taille_sortie);
    ser_chaud(&c, v);
    if (c.erreur || c.pos != AIRC_CHAUD_TAILLE) { return AIRC_LONGUEUR_INVALIDE; }
    return (int)c.pos;
}

int airc_serialiser_froid(const AircFroid *v, uint8_t *sortie, size_t taille_sortie)
{
    Ecr c;
    if (v == NULL || sortie == NULL) { return AIRC_ARGUMENT_INVALIDE; }
    if (taille_sortie < AIRC_FROID_TAILLE) { return AIRC_TAMPON_TROP_PETIT; }
    ecr_init(&c, sortie, taille_sortie);
    ser_froid(&c, v);
    if (c.erreur || c.pos != AIRC_FROID_TAILLE) { return AIRC_LONGUEUR_INVALIDE; }
    return (int)c.pos;
}

AircResultat airc_deserialiser_chaud(const uint8_t *charge, uint8_t longueur,
                                     AircChaud *sortie)
{
    Lec c;
    if (charge == NULL || sortie == NULL) { return AIRC_ARGUMENT_INVALIDE; }
    /* ⚠️ Plus long est ACCEPTE, plus court est REFUSE. Un emetteur plus recent
       peut ajouter des champs a la fin ; un decodeur ancien lit ce qu'il
       connait et ignore la suite (CDC EX-02). L'inverse — completer une charge
       trop courte par des zeros — fabriquerait une position 0,0 parfaitement
       lisible et parfaitement fausse. */
    if (longueur < AIRC_CHAUD_TAILLE) { return AIRC_LONGUEUR_INVALIDE; }
    memset(sortie, 0, sizeof *sortie);
    lec_init(&c, charge, longueur);
    deser_chaud(&c, sortie);
    return c.erreur ? AIRC_LONGUEUR_INVALIDE : AIRC_OK;
}

AircResultat airc_deserialiser_froid(const uint8_t *charge, uint8_t longueur,
                                     AircFroid *sortie)
{
    Lec c;
    if (charge == NULL || sortie == NULL) { return AIRC_ARGUMENT_INVALIDE; }
    if (longueur < AIRC_FROID_TAILLE) { return AIRC_LONGUEUR_INVALIDE; }
    memset(sortie, 0, sizeof *sortie);
    lec_init(&c, charge, longueur);
    deser_froid(&c, sortie);
    return c.erreur ? AIRC_LONGUEUR_INVALIDE : AIRC_OK;
}

/* ---------------------------------------------------------------------------
 *  Tailles et noms
 * ------------------------------------------------------------------------- */

int airc_taille_charge_attendue(uint8_t type)
{
    switch (type) {
        case AIRC_T_HDR:       return 62;
        case AIRC_T_INCERT:    return 6;   /* EF-613 : 3 x uint16_t pmille    */
        case AIRC_T_PIED:      return 16;  /* ⚠️ GELE — voir la regle d'evolution */
        case AIRC_T_DIAG:      return 36;  /* defaut D9 : t0 + 8 compteurs u32 */
        case AIRC_T_BATTEMENT: return 32;
        case AIRC_T_GNSS:      return 42;
        case AIRC_T_ENV:       return 16;
        case AIRC_T_SYS:       return 16;
        case AIRC_T_EVT:       return 20;
        case AIRC_T_ACC:       /* fallthrough — taille variable */
        case AIRC_T_GYR:
        case AIRC_T_MAG:       return 0;
        case AIRC_T_CAL:
        case AIRC_T_CHAUD:
        case AIRC_T_FROID:
        case AIRC_T_LIEN:
        case AIRC_T_EXP_SPECTRE:
        case AIRC_T_EXP_ORDRE: return 0;
        default:               return -1;
    }
}

const char *airc_nom_type(uint8_t type)
{
    switch (type) {
        case AIRC_T_HDR:         return "HDR";
        case AIRC_T_INCERT:      return "INCERT";
        case AIRC_T_PIED:        return "PIED";
        case AIRC_T_DIAG:        return "DIAG";
        case AIRC_T_BATTEMENT:   return "BATTEMENT";
        case AIRC_T_CAL:         return "CAL";
        case AIRC_T_EVT:         return "EVT";
        case AIRC_T_ACC:         return "ACC";
        case AIRC_T_GYR:         return "GYR";
        case AIRC_T_MAG:         return "MAG";
        case AIRC_T_GNSS:        return "GNSS";
        case AIRC_T_ENV:         return "ENV";
        case AIRC_T_SYS:         return "SYS";
        case AIRC_T_CHAUD:       return "CHAUD";
        case AIRC_T_FROID:       return "FROID";
        case AIRC_T_LIEN:        return "LIEN";
        case AIRC_T_EXP_SPECTRE: return "exp_SPECTRE";
        case AIRC_T_EXP_ORDRE:   return "exp_ORDRE";
        default:                 return "INCONNU";
    }
}

/* ---------------------------------------------------------------------------
 *  Encodage
 * ------------------------------------------------------------------------- */

int airc_encoder(uint8_t type, uint16_t sequence,
                 const uint8_t *charge, uint8_t longueur_charge,
                 uint8_t *sortie, size_t taille_sortie)
{
    if (sortie == NULL) {
        return AIRC_ARGUMENT_INVALIDE;
    }
    if (longueur_charge > 0u && charge == NULL) {
        return AIRC_ARGUMENT_INVALIDE;
    }

    size_t total = (size_t)AIRC_ENTETE_TAILLE + (size_t)longueur_charge + AIRC_CRC_TAILLE;
    if (taille_sortie < total) {
        return AIRC_TAMPON_TROP_PETIT;
    }

    sortie[0] = AIRC_SYNC0;
    sortie[1] = AIRC_SYNC1;
    sortie[2] = type;
    sortie[3] = longueur_charge;
    sortie[4] = (uint8_t)(sequence & 0xFFu);
    sortie[5] = (uint8_t)((sequence >> 8) & 0xFFu);

    if (longueur_charge > 0u) {
        memcpy(&sortie[AIRC_ENTETE_TAILLE], charge, longueur_charge);
    }

    /* Le CRC couvre tout SAUF le mot de synchro : un faux synchro suivi
       d'octets quelconques est ainsi rejete par le CRC, et la resynchronisation
       reprend a l'octet suivant. */
    uint16_t crc = airc_crc16(&sortie[2], (size_t)4u + longueur_charge);
    sortie[AIRC_ENTETE_TAILLE + longueur_charge]      = (uint8_t)(crc & 0xFFu);
    sortie[AIRC_ENTETE_TAILLE + longueur_charge + 1u] = (uint8_t)((crc >> 8) & 0xFFu);

    return (int)total;
}

int airc_encoder_trame(const AircTrame *trame, uint8_t *sortie, size_t taille_sortie)
{
    if (trame == NULL || sortie == NULL) {
        return AIRC_ARGUMENT_INVALIDE;
    }

    uint8_t charge[AIRC_CHARGE_MAX];
    Ecr c;
    ecr_init(&c, charge, sizeof charge);

    switch (trame->type) {
        case AIRC_T_HDR:       ser_entete   (&c, &trame->u.entete);    break;
        case AIRC_T_INCERT:    ser_incert   (&c, &trame->u.incert);    break;
        case AIRC_T_PIED:      ser_pied     (&c, &trame->u.pied);      break;
        case AIRC_T_DIAG:      ser_diag     (&c, &trame->u.diag);      break;
        case AIRC_T_BATTEMENT: ser_battement(&c, &trame->u.battement); break;
        case AIRC_T_ACC:
        case AIRC_T_GYR:
        case AIRC_T_MAG:       ser_bloc     (&c, &trame->u.bloc);      break;
        case AIRC_T_GNSS:      ser_gnss     (&c, &trame->u.gnss);      break;
        case AIRC_T_ENV:       ser_env      (&c, &trame->u.env);       break;
        case AIRC_T_SYS:       ser_sys      (&c, &trame->u.sys);       break;
        case AIRC_T_EVT:       ser_evenement(&c, &trame->u.evenement); break;
        default:
            /* Type non structure : la charge brute est recopiee telle quelle.
               C'est ce qui permet a un emetteur d'introduire un type que ce
               decodeur ne connait pas encore (CDC EX-01).

               Pas de test de borne ici, et ce n'est pas un oubli : le TYPE
               garantit l'invariant. `longueur_charge` est un uint8_t, donc
               <= 255 = AIRC_CHARGE_MAX, qui est aussi la taille de `brut`.
               L'assertion de compilation en tete de fichier fige cette
               dependance : si AIRC_CHARGE_MAX descendait sous 255, la
               compilation echouerait au lieu de laisser passer un depassement
               silencieux. */
            memcpy(charge, trame->u.brut, trame->longueur_charge);
            c.pos = trame->longueur_charge;
            c.erreur = false;
            break;
    }

    if (c.erreur || c.pos > AIRC_CHARGE_MAX) {
        return AIRC_LONGUEUR_INVALIDE;
    }

    return airc_encoder(trame->type, trame->sequence,
                        charge, (uint8_t)c.pos, sortie, taille_sortie);
}

/* ---------------------------------------------------------------------------
 *  Decodage d'une trame isolee
 * ------------------------------------------------------------------------- */

AircResultat airc_decoder(const uint8_t *octets, size_t taille,
                          AircTrame *sortie, size_t *consomme)
{
    if (consomme != NULL) { *consomme = 0; }
    if (octets == NULL || sortie == NULL) { return AIRC_ARGUMENT_INVALIDE; }

    if (taille < AIRC_ENTETE_TAILLE) { return AIRC_INCOMPLET; }
    if (octets[0] != AIRC_SYNC0 || octets[1] != AIRC_SYNC1) { return AIRC_SYNC_ABSENT; }

    uint8_t  type     = octets[2];
    uint8_t  longueur = octets[3];
    uint16_t sequence = (uint16_t)octets[4] | (uint16_t)((uint16_t)octets[5] << 8);

    size_t total = (size_t)AIRC_ENTETE_TAILLE + (size_t)longueur + AIRC_CRC_TAILLE;
    if (taille < total) { return AIRC_INCOMPLET; }

    uint16_t crc_calcule = airc_crc16(&octets[2], (size_t)4u + longueur);
    uint16_t crc_recu    = (uint16_t)octets[AIRC_ENTETE_TAILLE + longueur]
                         | (uint16_t)((uint16_t)octets[AIRC_ENTETE_TAILLE + longueur + 1u] << 8);

    if (crc_calcule != crc_recu) {
        /* Ne PAS consommer : le mot de synchro etait peut-etre fortuit, et la
           vraie trame commence peut-etre un octet plus loin. C'est l'analyseur
           en flux qui decide d'avancer d'un octet. */
        return AIRC_CRC_FAUX;
    }

    /* A partir d'ici la trame est integre : elle est consommee quoi qu'il
       arrive, y compris si son type est inconnu. */
    if (consomme != NULL) { *consomme = total; }

    memset(sortie, 0, sizeof *sortie);
    sortie->type             = type;
    sortie->sequence         = sequence;
    sortie->longueur_charge  = longueur;
    sortie->experimental     = airc_type_experimental(type);

    const uint8_t *charge = &octets[AIRC_ENTETE_TAILLE];
    Lec c;
    lec_init(&c, charge, longueur);

    switch (type) {
        case AIRC_T_HDR:       deser_entete   (&c, &sortie->u.entete);    break;
        case AIRC_T_INCERT:    deser_incert   (&c, &sortie->u.incert);    break;
        case AIRC_T_PIED:      deser_pied     (&c, &sortie->u.pied);      break;
        case AIRC_T_DIAG:      deser_diag     (&c, &sortie->u.diag);      break;
        case AIRC_T_BATTEMENT: deser_battement(&c, &sortie->u.battement); break;
        case AIRC_T_ACC:
        case AIRC_T_GYR:
        case AIRC_T_MAG:       deser_bloc     (&c, &sortie->u.bloc);      break;
        case AIRC_T_GNSS:      deser_gnss     (&c, &sortie->u.gnss);      break;
        case AIRC_T_ENV:       deser_env      (&c, &sortie->u.env);       break;
        case AIRC_T_SYS:       deser_sys      (&c, &sortie->u.sys);       break;
        case AIRC_T_EVT:       deser_evenement(&c, &sortie->u.evenement); break;
        default:
            /* CDC EX-01 : « Un decodeur DOIT ignorer proprement un type inconnu
               et poursuivre la lecture sans erreur. » La charge brute est
               conservee : un outil plus recent pourra la relire. */
            memcpy(sortie->u.brut, charge, longueur);
            return AIRC_TYPE_INCONNU;
    }

    if (c.erreur) {
        /* Charge trop courte pour le type annonce, ou champ hors bornes
           (nb_echantillons > maximum). La trame est integre mais malformee :
           on la signale sans jamais avoir lu hors des limites. */
        return AIRC_LONGUEUR_INVALIDE;
    }

    return AIRC_OK;
}

/* ---------------------------------------------------------------------------
 *  Analyseur en flux
 *
 *  ⚠️ C'est LA cible de fuzzing (CDC ENF-304, EF-501, EF-505). La station sol
 *  lit un canal radio bruite : ce n'est pas une entree « en general correcte »,
 *  c'est une entree HOSTILE au sens strict.
 * ------------------------------------------------------------------------- */

void airc_analyseur_init(AircAnalyseur *a)
{
    if (a == NULL) { return; }
    memset(a, 0, sizeof *a);
}

/* Retire `n` octets en tete du tampon. */
static void analyseur_avancer(AircAnalyseur *a, size_t n)
{
    if (n >= a->remplissage) {
        a->remplissage = 0;
        return;
    }
    memmove(a->tampon, a->tampon + n, a->remplissage - n);
    a->remplissage -= n;
}

/* Tente d'extraire autant de trames que possible du tampon courant. */
static void analyseur_vider(AircAnalyseur *a, AircRappelTrame rappel, void *contexte)
{
    for (;;) {
        if (a->remplissage < AIRC_ENTETE_TAILLE) { return; }

        /* Recherche du mot de synchro. Tout octet qui precede est rejete. */
        if (a->tampon[0] != AIRC_SYNC0 || a->tampon[1] != AIRC_SYNC1) {
            size_t saut = 1;
            while (saut + 1u < a->remplissage) {
                if (a->tampon[saut] == AIRC_SYNC0 && a->tampon[saut + 1u] == AIRC_SYNC1) {
                    break;
                }
                ++saut;
            }
            if (saut + 1u >= a->remplissage) {
                /* Aucun synchro complet : on garde le dernier octet, il peut
                   etre la premiere moitie d'un synchro a cheval sur deux
                   appels. */
                size_t garde = (a->remplissage > 0u) ? 1u : 0u;
                a->nb_octets_rejetes += (uint32_t)(a->remplissage - garde);
                if (garde == 1u) { a->tampon[0] = a->tampon[a->remplissage - 1u]; }
                a->remplissage = garde;
                return;
            }
            a->nb_octets_rejetes += (uint32_t)saut;
            a->nb_resync++;
            analyseur_avancer(a, saut);
            continue;
        }

        AircTrame trame;
        size_t    consomme = 0;
        AircResultat r = airc_decoder(a->tampon, a->remplissage, &trame, &consomme);

        if (r == AIRC_INCOMPLET) {
            /* Il manque des octets. Si le tampon est deja plein, c'est que la
               longueur annoncee est incoherente avec ce qui arrive : on avance
               d'un octet pour ne pas se bloquer definitivement. */
            if (a->remplissage >= AIRC_TRAME_MAX) {
                a->nb_octets_rejetes++;
                a->nb_resync++;
                analyseur_avancer(a, 1);
                continue;
            }
            return;
        }

        if (r == AIRC_CRC_FAUX) {
            a->nb_crc_faux++;
            a->nb_resync++;
            analyseur_avancer(a, 1);   /* le synchro etait fortuit */
            continue;
        }

        if (r == AIRC_SYNC_ABSENT || r == AIRC_ARGUMENT_INVALIDE) {
            analyseur_avancer(a, 1);
            continue;
        }

        /* AIRC_OK, AIRC_TYPE_INCONNU ou AIRC_LONGUEUR_INVALIDE : la trame est
           integre, elle est consommee.

           ⚠️ Les trois cas sont comptes. Une trame dont le CRC est bon mais
           dont la charge est incoherente avec son type ne doit PAS s'evaporer
           en silence : c'est exactement le genre de perte qui rend un log
           inexplicable trois semaines plus tard (CDC ENF-306). */
        if (r == AIRC_TYPE_INCONNU)      { a->nb_type_inconnu++; }
        else if (r == AIRC_OK)           { a->nb_trames_ok++;    }
        else if (r == AIRC_LONGUEUR_INVALIDE) { a->nb_malformees++; }

        if (rappel != NULL && (r == AIRC_OK || r == AIRC_TYPE_INCONNU)) {
            rappel(&trame, r, contexte);
        }

        if (consomme == 0u) {
            /* Garde-fou : ne peut pas arriver, mais garantit qu'aucun chemin
               ne boucle indefiniment. Le fuzzer le verifie. */
            analyseur_avancer(a, 1);
        } else {
            analyseur_avancer(a, consomme);
        }
    }
}

void airc_analyseur_alimenter(AircAnalyseur *a, const uint8_t *octets, size_t n,
                              AircRappelTrame rappel, void *contexte)
{
    if (a == NULL || (octets == NULL && n > 0u)) { return; }

    size_t offset = 0;
    while (offset < n) {
        size_t place = sizeof a->tampon - a->remplissage;

        if (place == 0u) {
            /* Tampon plein sans trame extractible : la tete ne peut pas etre
               un debut de trame valide. On avance d'un octet. */
            a->nb_octets_rejetes++;
            analyseur_avancer(a, 1);
            place = sizeof a->tampon - a->remplissage;
        }

        size_t bloc = n - offset;
        if (bloc > place) { bloc = place; }

        memcpy(a->tampon + a->remplissage, octets + offset, bloc);
        a->remplissage += bloc;
        offset         += bloc;

        analyseur_vider(a, rappel, contexte);
    }
}

/* Voir airc_trames.h : ce vocabulaire est partage entre le vehicule (qui
 * emet), la station sol (qui affiche) et le PC (qui analyse). Un seul endroit.
 *
 * ⚠️ Rend le nom du PREMIER bit leve. Un evenement DEFAUT_SYS porte une cause
 * et une seule (l'emetteur en emet un par transition) : afficher « la
 * premiere » n'est donc pas un choix arbitraire, c'est la seule. */
const char *airc_nom_cause_defaut(int32_t masque)
{
    const unsigned m = (unsigned)masque;
    if (m & AIRC_DEF_SD_ABSENTE)          { return "SD ABSENTE"; }
    if (m & AIRC_DEF_SD_SATUREE)          { return "SD PLEINE"; }
    if (m & AIRC_DEF_SOUS_TENSION)        { return "SOUS-TENS."; }
    if (m & AIRC_DEF_CAPTEUR_MUET)        { return "CAPT. MUET"; }
    if (m & AIRC_DEF_TAMPON_SATURE)       { return "TAMPON SAT"; }
    if (m & AIRC_DEF_AUTONOMIE_BASSE)     { return "AUTONOMIE"; }
    if (m & AIRC_DEF_AUTONOMIE_INCONNUE)  { return "AUTON. ?"; }
    if (m & AIRC_DEF_CHARGE_CPU)          { return "CPU"; }
    if (m & AIRC_DEF_DEMANDE_MODE_PERDUE) { return "MODE PERDU"; }
    if (m & AIRC_DEF_BUDGET_RADIO)        { return "BUDGET RF"; }
    if (m & AIRC_DEF_CADENCE_DEGRADEE)    { return "CADENCE"; }
    return "?";
}
