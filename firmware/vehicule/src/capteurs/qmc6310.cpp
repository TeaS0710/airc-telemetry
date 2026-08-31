/* ===========================================================================
 *  AI_RC — pilote QMC6310U, implementation
 *
 *  Lire l'en-tete qmc6310.h avant ce fichier : ce capteur n'est pas une
 *  boussole, sa saturation est un cas nominal, et son offset ne se soustrait
 *  jamais a bord.
 *  ========================================================================= */

#include "qmc6310.h"

#include <Arduino.h>
#include <string.h>   /* memset : mise a zero de l'etat a l'init, uniquement */
#include <stdio.h>    /* snprintf : mise en texte du diagnostic, uniquement  */

/* ---------------------------------------------------------------------------
 *  Cartographie des registres — fiche QMC6310
 *
 *  ⚠️ Comme pour le QMI8658, ces adresses ne sont pas crues sur parole :
 *     l'identite est verifiee et chaque registre de configuration est RELU.
 * ------------------------------------------------------------------------- */
#define REG_ID          0x00u
#define REG_DONNEES     0x01u   /* X_L, X_H, Y_L, Y_H, Z_L, Z_H, petit-boutiste */
#define REG_ETAT        0x09u
#define REG_CTRL1       0x0Au   /* OSR2[7:6] OSR1[5:4] ODR[3:2] MODE[1:0]      */
#define REG_CTRL2       0x0Bu   /* RST[7] AUTOTEST[6] RNG[3:2] SET/RESET[1:0]  */
#define REG_SIGNE       0x29u   /* signe des axes — particularite QST          */

#define ETAT_PRETE      0x01u   /* donnee neuve disponible                     */
#define ETAT_DEBORDE    0x02u   /* debordement de la chaine de mesure          */

#define CTRL2_RESET     0x80u

/* Modes de mesure, CTRL1 bits [1:0]. */
#define MODE_SUSPENDU   0x00u
#define MODE_NORMAL     0x01u   /* mesure continue a la cadence programmee     */

/* Cadences, index = code registre CTRL1 bits [3:2]. */
static const uint16_t k_cadence_hz[4] = { 10u, 50u, 100u, 200u };

/* Plages, index = code registre CTRL2 bits [3:2].
 * Sensibilite QST correspondante : 1000, 2500, 3750 et 15000 LSB/G — soit
 * 30000 comptes de pleine echelle dans les quatre cas. C'est ce qui rend le
 * quantum de la plage +/-30 G exactement egal a 1 mG. */
static const uint8_t k_plage_g[4] = { 30u, 12u, 8u, 2u };

/* ===========================================================================
 *  Etat du DERNIER echec de bus — pour que qmc6310_texte_echec() nomme le
 *  registre fautif et les deux valeurs (regle 2 du plan : instrumenter avant
 *  de reparer).
 *
 *  ⚠️ qmc6310_texte_echec(code) ne prend QUE le code d'echec : c'est
 *     l'appelant unique (principal.cpp, `qmc6310_texte_echec(s_mag.echec)`,
 *     hors du perimetre de ce lot) qui fixe ce contrat. L'instance porte deja
 *     `registre_fautif` / `valeur_ecrite` / `valeur_relue` (qmc6310.h) ; ce
 *     miroir de module les rend visibles a une fonction qui ne recoit pas le
 *     pointeur d'instance. Une seule instance de ce pilote existe dans le
 *     systeme (s_mag), donc un etat de module ne perd aucune information.
 * ========================================================================= */
static uint8_t s_dernier_registre        = 0u;
static uint8_t s_derniere_valeur_ecrite  = 0u;
static uint8_t s_derniere_valeur_relue   = 0u;

/* ===========================================================================
 *  Acces au bus
 * ========================================================================= */

static bool ecrire_registre(Qmc6310 *e, uint8_t reg, uint8_t valeur)
{
    e->cfg.bus->beginTransmission(e->cfg.adresse);
    e->cfg.bus->write(reg);
    e->cfg.bus->write(valeur);
    return (e->cfg.bus->endTransmission() == 0);
}

static bool lire_registres(Qmc6310 *e, uint8_t reg, uint8_t *dest, uint8_t nb)
{
    e->cfg.bus->beginTransmission(e->cfg.adresse);
    e->cfg.bus->write(reg);
    /* endTransmission(false) : redemarrage sans liberer le bus. Liberer puis
       reprendre laisserait une fenetre ou un autre maitre pourrait s'inserer —
       il n'y en a pas ici, mais la sequence reste celle de la fiche. */
    if (e->cfg.bus->endTransmission(false) != 0) { return false; }

    uint8_t recus = e->cfg.bus->requestFrom((int)e->cfg.adresse, (int)nb, (int)true);
    if (recus != nb) {
        /* Vidange de ce qui a pu arriver : un octet orphelin decalerait la
           lecture suivante d'un rang, et un decalage d'un rang produit des
           valeurs plausibles et fausses. */
        while (e->cfg.bus->available() > 0) { (void)e->cfg.bus->read(); }
        return false;
    }
    for (uint8_t i = 0; i < nb; ++i) { dest[i] = (uint8_t)e->cfg.bus->read(); }
    return true;
}

/* Ecrit UN registre et le relit pour verification (regle 2 : aucune ecriture
 * de configuration n'est crue sur parole). Reservee aux registres documentes
 * Read/Write dans la fiche (0x0A, 0x0B) — voir ecrire_seul() pour le cas
 * write-only. */
static bool ecrire_et_verifier(Qmc6310 *e, uint8_t reg, uint8_t valeur)
{
    if (!ecrire_registre(e, reg, valeur)) {
        e->echec = QMC6310_E_BUS_MUET;
        e->registre_fautif = reg;
        e->valeur_ecrite   = valeur;
        s_dernier_registre       = reg;
        s_derniere_valeur_ecrite = valeur;
        return false;
    }
    delayMicroseconds(200);
    uint8_t relu = 0u;
    if (!lire_registres(e, reg, &relu, 1u)) {
        e->echec = QMC6310_E_BUS_MUET;
        e->registre_fautif = reg;
        e->valeur_ecrite   = valeur;
        s_dernier_registre       = reg;
        s_derniere_valeur_ecrite = valeur;
        return false;
    }
    if (relu != valeur) {
        e->echec = QMC6310_E_RELECTURE;
        e->registre_fautif = reg;
        e->valeur_ecrite   = valeur;
        e->valeur_relue    = relu;
        s_dernier_registre       = reg;
        s_derniere_valeur_ecrite = valeur;
        s_derniere_valeur_relue  = relu;
        return false;
    }
    return true;
}

/* Ecrit UN registre SANS le relire — reservee aux registres write-only.
 *
 * ⚠️ REG_SIGNE (0x29) est le seul cas d'usage aujourd'hui. Source primaire :
 * QST QMC6310 Datasheet Rev.C (Doc# 13-52-17), section 9.1 Table 14
 * « Register Map » — l'unique tableau qui fait autorite pour l'acces R/W de
 * chaque registre — ne couvre QUE 0x00-0x0B ; 0x29 en est absent. La meme
 * fiche n'emploie 0x29 QUE en ecriture, dans les trois exemples de la
 * section 7 (Normal/Continuous/Self-test Mode Setup), jamais en lecture.
 * Le relire n'est donc pas une precaution supplementaire : c'est interroger
 * un registre hors de l'espace documente comme lisible, et le resultat n'a
 * aucune raison de valoir ce qui a ete ecrit. C'est ce qui produisait
 * « relecture registre fausse » : une faute de conception du pilote, pas une
 * panne du capteur (A03 : la puce ACQUITTE bien a 0x1C). */
static bool ecrire_seul(Qmc6310 *e, uint8_t reg, uint8_t valeur)
{
    if (!ecrire_registre(e, reg, valeur)) {
        e->echec = QMC6310_E_BUS_MUET;
        e->registre_fautif = reg;
        e->valeur_ecrite   = valeur;
        s_dernier_registre       = reg;
        s_derniere_valeur_ecrite = valeur;
        return false;
    }
    return true;
}

/* ===========================================================================
 *  Textes
 * ========================================================================= */

const char *qmc6310_texte_echec(Qmc6310Echec code)
{
    /* ⚠️ Tampon statique, pas d'allocation (discipline C++17 restreint) :
       une seule chaine vit a la fois, ce qui suffit a l'unique appelant
       (`Serial.printf("[boot] QMC6310 : %s\n", qmc6310_texte_echec(...))`,
       principal.cpp, imprime aussitot). */
    static char tampon[80];

    switch (code) {
        case QMC6310_OK:                return "ok";
        case QMC6310_E_CONFIG_INVALIDE: return "config invalide";
        case QMC6310_E_BUS_MUET:
            snprintf(tampon, sizeof tampon,
                     "bus I2C muet (registre 0x%02X, ecriture attendue 0x%02X)",
                     s_dernier_registre, s_derniere_valeur_ecrite);
            return tampon;
        case QMC6310_E_IDENTITE:        return "identite inattendue";
        case QMC6310_E_RELECTURE:
            snprintf(tampon, sizeof tampon,
                     "relecture registre fausse : registre 0x%02X ecrit=0x%02X relu=0x%02X",
                     s_dernier_registre, s_derniere_valeur_ecrite, s_derniere_valeur_relue);
            return tampon;
        case QMC6310_E_PAS_INITIALISE:  return "pilote non initialise";
        default:                        return "inconnu";
    }
}

const char *qmc6310_texte_motif_offset(Qmc6310MotifOffset motif)
{
    switch (motif) {
        case QMC6310_OFFSET_VALIDE:       return "valide";
        case QMC6310_OFFSET_EN_COURS:     return "releve incomplet";
        case QMC6310_OFFSET_SATURE:       return "sature : courant present";
        case QMC6310_OFFSET_DISPERSE:     return "disperse : vehicule non immobile";
        case QMC6310_OFFSET_AUCUN_RELEVE: return "aucun releve";
        default:                          return "inconnu";
    }
}

/* ===========================================================================
 *  Configuration
 * ========================================================================= */

void qmc6310_config_defaut(Qmc6310Config *c)
{
    if (c == NULL) { return; }

    c->bus        = NULL;      /* a fournir : &Wire sur la T-Beam Supreme */
    c->adresse    = 0x1Cu;
    c->cadence_hz = 200u;      /* EF-109b */

    c->pleine_echelle_g    = 30u;   /* EF-109b, systematiquement */
    c->echelle_mg_par_lsb  = 1;     /* 1000 LSB/G a +/-30 G */

    /* ⚠️ Sur-echantillonnage MINIMAL, et c'est un choix, pas un defaut.
       Moyenner reduit le bruit mais ECRASE LES CRETES — or sur cette voie ce
       sont precisement les cretes qui portent l'information (appels de courant,
       instants de saturation). Un moniteur de perturbation qui lisse ses pics
       ne mesure plus la perturbation. */
    c->code_osr1 = 0x03u;
    c->code_osr2 = 0x00u;

    c->valeur_registre_signe = 0x06u;
    c->identite_attendue     = 0x80u;
    c->fige_seuil            = AIRC_FIGE_SEUIL_DEFAUT;

    c->offset_dispersion_max_lsb = 30;
}

static int cadence_vers_code(uint16_t hz)
{
    for (int i = 0; i < 4; ++i) {
        if (k_cadence_hz[i] == hz) { return i; }
    }
    return -1;
}

static int plage_vers_code(uint8_t g)
{
    for (int i = 0; i < 4; ++i) {
        if (k_plage_g[i] == g) { return i; }
    }
    return -1;
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

bool qmc6310_init(Qmc6310 *e, const Qmc6310Config *cfg)
{
    if (e == NULL) { return false; }
    memset(e, 0, sizeof *e);
    e->echec         = QMC6310_OK;
    e->offset.motif  = QMC6310_OFFSET_AUCUN_RELEVE;

    if (cfg == NULL || cfg->bus == NULL || cfg->adresse == 0u ||
        cadence_vers_code(cfg->cadence_hz) < 0 ||
        cfg->code_osr1 > 3u || cfg->code_osr2 > 3u) {
        e->echec = QMC6310_E_CONFIG_INVALIDE;
        return false;
    }
    /* ⚠️ EF-109b impose +/-30 G systematiquement, et c'est la seule plage dont
       le quantum entier (1 mG) rend le seuil du noyau partage fidele. Toute
       autre plage est REFUSEE plutot que silencieusement acceptee. */
    if (cfg->pleine_echelle_g != 30u || cfg->echelle_mg_par_lsb != 1) {
        e->echec = QMC6310_E_CONFIG_INVALIDE;
        return false;
    }
    e->cfg = *cfg;

    /* --- presence sur le bus --------------------------------------------- */
    uint8_t id = 0u;
    if (!lire_registres(e, REG_ID, &id, 1u)) {
        e->echec = QMC6310_E_BUS_MUET;
        return false;
    }
    e->diag.identite = id;
    if (id != e->cfg.identite_attendue) {
        e->echec = QMC6310_E_IDENTITE;
        return false;
    }

    /* --- reset logiciel ---------------------------------------------------
       Le registre de reset s'auto-efface : il n'est PAS relu, contrairement aux
       registres de configuration. Le verifier reviendrait a exiger qu'un bit
       qui doit disparaitre soit encore la. */
    if (!ecrire_registre(e, REG_CTRL2, CTRL2_RESET)) {
        e->echec = QMC6310_E_BUS_MUET;
        return false;
    }
    delay(10);

    /* --- signe des axes ---------------------------------------------------
       Particularite QST : sans cette ecriture, la polarite des axes n'est pas
       celle de la fiche. Sur une voie « moniteur de perturbation » l'erreur ne
       se verrait pas — raison de plus pour l'ecrire explicitement et la
       journaliser plutot que de dependre d'un defaut de mise sous tension.

       ⚠️ ECRIT SEUL, PAS RELU. REG_SIGNE (0x29) est absent du Register Map
       (Table 14) de la fiche QST QMC6310 Rev.C — voir le commentaire de
       ecrire_seul() ci-dessus pour la source complete. Le relire causait
       QMC6310_E_RELECTURE alors que la puce repondait correctement : c'etait
       une faute de conception de ce pilote, pas une panne du capteur. */
    if (!ecrire_seul(e, REG_SIGNE, e->cfg.valeur_registre_signe)) {
        return false;
    }

    /* --- plage --------------------------------------------------------- */
    int code_plage = plage_vers_code(e->cfg.pleine_echelle_g);
    if (code_plage < 0) {
        e->echec = QMC6310_E_CONFIG_INVALIDE;
        return false;
    }
    e->diag.ctrl2_ecrit = (uint8_t)((uint8_t)code_plage << 2);
    if (!ecrire_et_verifier(e, REG_CTRL2, e->diag.ctrl2_ecrit)) { return false; }

    /* --- cadence, sur-echantillonnage, mode ------------------------------ */
    int code_cadence = cadence_vers_code(e->cfg.cadence_hz);
    e->diag.ctrl1_ecrit = (uint8_t)(((uint8_t)(e->cfg.code_osr2 & 0x03u) << 6)
                                  | ((uint8_t)(e->cfg.code_osr1 & 0x03u) << 4)
                                  | ((uint8_t)code_cadence << 2)
                                  | MODE_NORMAL);
    if (!ecrire_et_verifier(e, REG_CTRL1, e->diag.ctrl1_ecrit)) { return false; }

    e->diag.cadence_reelle_hz = k_cadence_hz[code_cadence];
    e->diag.pleine_echelle_g  = e->cfg.pleine_echelle_g;

    for (int i = 0; i < 3; ++i) {
        airc_fige_init(&e->fige[i], e->cfg.fige_seuil);
    }

    e->initialise = true;
    return true;
}

/* ===========================================================================
 *  Lecture
 * ========================================================================= */

bool qmc6310_lire(Qmc6310 *e, Qmc6310Mesure *mesure, uint64_t maintenant_us)
{
    if (e == NULL || mesure == NULL) { return false; }

    mesure->x = 0; mesure->y = 0; mesure->z = 0;
    mesure->t_us = maintenant_us;
    mesure->drapeaux = AIRC_Q_OK;
    mesure->debordement_capteur = false;

    if (!e->initialise) {
        e->echec = QMC6310_E_PAS_INITIALISE;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    /* --- donnee neuve ? Aucune attente : on repasse plus tard. ------------ */
    uint8_t etat = 0u;
    if (!lire_registres(e, REG_ETAT, &etat, 1u)) {
        e->diag.nb_erreurs_bus++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }
    if ((etat & ETAT_PRETE) == 0u) {
        e->diag.nb_non_pretes++;
        return false;
    }

    uint8_t d[6];
    if (!lire_registres(e, REG_DONNEES, d, 6u)) {
        e->diag.nb_erreurs_bus++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    /* Petit-boutiste, 16 bits signes. Valeurs BRUTES (EF-108) : aucune
       correction d'offset, aucune mise a l'echelle, aucun bornage. */
    mesure->x = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    mesure->y = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    mesure->z = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));

    e->diag.nb_mesures++;

    /* --- saturation, critere 1 : le capteur lui-meme --------------------- */
    if ((etat & ETAT_DEBORDE) != 0u) {
        mesure->debordement_capteur = true;
        mesure->drapeaux |= AIRC_Q_SATURE;
        e->diag.nb_debordements_capteur++;
    }

    /* --- saturation, critere 2 : le seuil du noyau partage ---------------
       airc_verifier_magneto() compare |valeur| x echelle a AIRC_CHAMP_SATURATION
       (29500 mG). A +/-30 G le quantum vaut exactement 1 mG, donc la conversion
       entiere est FIDELE et la fonction commune est utilisable telle quelle —
       c'est la meme definition du seuil que sur le PC et dans le fuzzer. */
    {
        int16_t vx = mesure->x, vy = mesure->y, vz = mesure->z;
        uint16_t d_mag = airc_verifier_magneto(&vx, &vy, &vz, 1u,
                                               e->cfg.echelle_mg_par_lsb);
        mesure->drapeaux |= d_mag;
    }

    if ((mesure->drapeaux & AIRC_Q_SATURE) != 0u) {
        e->diag.nb_saturations++;
        /* ⚠️ La valeur est CONSERVEE (ENF-301). On signale « au moins tant »,
           on ne remplace pas par une valeur qui aurait l'air mesuree. */
    }

    /* --- valeur figee ---------------------------------------------------- */
    {
        const int32_t axes[3] = { mesure->x, mesure->y, mesure->z };
        for (int i = 0; i < 3; ++i) {
            if (airc_fige_maj(&e->fige[i], axes[i])) {
                mesure->drapeaux |= AIRC_Q_FIGE;
            }
        }
    }

    /* --- alimentation du releve d'offset, EF-109c ------------------------ */
    if (e->releve_actif && e->releve_nb < e->releve_cible) {
        const int32_t axes[3] = { mesure->x, mesure->y, mesure->z };
        for (int i = 0; i < 3; ++i) {
            e->releve_somme[i] += axes[i];
            if (e->releve_nb == 0u) {
                e->releve_min[i] = axes[i];
                e->releve_max[i] = axes[i];
            } else {
                if (axes[i] < e->releve_min[i]) { e->releve_min[i] = axes[i]; }
                if (axes[i] > e->releve_max[i]) { e->releve_max[i] = axes[i]; }
            }
        }
        if ((mesure->drapeaux & AIRC_Q_SATURE) != 0u) { e->releve_sature = true; }
        e->releve_nb++;
    }

    return true;
}

/* ===========================================================================
 *  Releve d'offset a courant nul — EF-109c
 * ========================================================================= */

void qmc6310_offset_debut(Qmc6310 *e, uint16_t nb_echantillons)
{
    if (e == NULL || !e->initialise || nb_echantillons == 0u) { return; }

    e->releve_actif  = true;
    e->releve_cible  = nb_echantillons;
    e->releve_nb     = 0u;
    e->releve_sature = false;
    for (int i = 0; i < 3; ++i) {
        e->releve_somme[i] = 0;
        e->releve_min[i]   = 0;
        e->releve_max[i]   = 0;
    }

    e->offset.valide = false;
    e->offset.motif  = QMC6310_OFFSET_EN_COURS;
}

bool qmc6310_offset_pret(const Qmc6310 *e)
{
    if (e == NULL) { return false; }
    return e->releve_actif && (e->releve_nb >= e->releve_cible);
}

bool qmc6310_offset_conclure(Qmc6310 *e, Qmc6310Offset *sortie)
{
    if (e == NULL) { return false; }

    if (!e->releve_actif || e->releve_nb == 0u) {
        e->offset.motif  = QMC6310_OFFSET_AUCUN_RELEVE;
        e->offset.valide = false;
        if (sortie != NULL) { *sortie = e->offset; }
        return false;
    }

    for (int i = 0; i < 3; ++i) {
        /* Moyenne entiere, arrondie au plus proche en tenant compte du signe :
           une troncature vers zero biaiserait l'offset d'un demi-LSB dans la
           direction du signe, ce qui est petit mais systematique. */
        int64_t s = e->releve_somme[i];
        int64_t n = (int64_t)e->releve_nb;
        e->offset.moyenne[i] = (int32_t)((s >= 0) ? (s + n / 2) / n
                                                  : (s - n / 2) / n);
        e->offset.dispersion[i] = e->releve_max[i] - e->releve_min[i];
    }
    e->offset.nb_echantillons = e->releve_nb;
    e->releve_actif = false;

    if (e->releve_nb < e->releve_cible) {
        e->offset.motif  = QMC6310_OFFSET_EN_COURS;
        e->offset.valide = false;
    } else if (e->releve_sature) {
        /* Du courant circulait : ce n'est pas un zero, c'est une mesure. */
        e->offset.motif  = QMC6310_OFFSET_SATURE;
        e->offset.valide = false;
    } else {
        int32_t dmax = 0;
        for (int i = 0; i < 3; ++i) {
            if (e->offset.dispersion[i] > dmax) { dmax = e->offset.dispersion[i]; }
        }
        if (dmax > e->cfg.offset_dispersion_max_lsb) {
            e->offset.motif  = QMC6310_OFFSET_DISPERSE;
            e->offset.valide = false;
        } else {
            e->offset.motif  = QMC6310_OFFSET_VALIDE;
            e->offset.valide = true;
        }
    }

    if (sortie != NULL) { *sortie = e->offset; }
    return e->offset.valide;
}

const Qmc6310Offset *qmc6310_offset(const Qmc6310 *e)
{
    return (e != NULL) ? &e->offset : NULL;
}

const Qmc6310Diag *qmc6310_diag(const Qmc6310 *e)
{
    return (e != NULL) ? &e->diag : NULL;
}
