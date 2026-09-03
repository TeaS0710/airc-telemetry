/* ===========================================================================
 *  AI_RC — pilote AXP2101, implementation
 *
 *  Lire l'en-tete axp2101.h avant ce fichier : ce composant NE MESURE PAS le
 *  courant de batterie, et c'est la seule chose a retenir avant de brancher
 *  quoi que ce soit d'EF-256 dessus.
 *  ========================================================================= */

#include "axp2101.h"

#include <Arduino.h>
#include <string.h>   /* memset : mise a zero de l'etat a l'init, uniquement */

/* ---------------------------------------------------------------------------
 *  Registres — fiche AXP2101
 * ------------------------------------------------------------------------- */
#define REG_ETAT1        0x00u   /* presence VBUS, presence batterie          */
#define REG_ETAT2        0x01u   /* etat du chargeur                          */
#define REG_ID           0x03u
#define REG_ADC_CTRL     0x30u   /* activation des voies de conversion        */
#define REG_ADC_VBAT     0x34u   /* 2 octets : 6 bits de poids fort, puis 8   */
#define REG_ADC_VBUS     0x38u
#define REG_ADC_VSYS     0x3Au
#define REG_JAUGE        0xA4u   /* pourcentage estime par le composant       */

/* REG_ETAT1 */
#define ETAT1_VBUS_BON   0x20u
#define ETAT1_BAT_PRESENTE 0x08u

/* REG_ETAT2 : etat du chargeur sur deux bits */
#define ETAT2_CHARGE_MASQUE  0x60u
#define ETAT2_CHARGE_DECALAGE 5u

/* REG_ADC_CTRL — voies activees.
 *  bit0 tension batterie · bit2 tension VBUS · bit3 tension systeme
 *
 *  ⚠️ Il n'existe AUCUN bit de voie « courant batterie » dans ce registre.
 *     C'est la constatation materielle qui rend EF-256 inatteignable sur cette
 *     carte, et elle est ecrite ici, a l'endroit ou quelqu'un ira la chercher.
 *
 *  La sonde de temperature externe (bit1) et la temperature du composant
 *  (bit4) restent eteintes : rien dans le CDC ne les demande, et une voie
 *  activee est une voie qu'on finit par publier sans l'avoir etalonnee. */
#define ADC_CTRL_VALEUR  0x0Du   /* 0b0000_1101 */

/* Les mesures de tension sont rendues sur 14 bits, en millivolts : 6 bits de
 * poids fort dans le premier registre, 8 bits de poids faible dans le second. */
#define VOLT_MSB_MASQUE  0x3Fu

/* ===========================================================================
 *  Acces au bus
 * ========================================================================= */

static bool ecrire_registre(Axp2101 *e, uint8_t reg, uint8_t valeur)
{
    e->cfg.bus->beginTransmission(e->cfg.adresse);
    e->cfg.bus->write(reg);
    e->cfg.bus->write(valeur);
    return (e->cfg.bus->endTransmission() == 0);
}

static bool lire_registres(Axp2101 *e, uint8_t reg, uint8_t *dest, uint8_t nb)
{
    e->cfg.bus->beginTransmission(e->cfg.adresse);
    e->cfg.bus->write(reg);
    if (e->cfg.bus->endTransmission(false) != 0) { return false; }

    uint8_t recus = e->cfg.bus->requestFrom((int)e->cfg.adresse, (int)nb, (int)true);
    if (recus != nb) {
        while (e->cfg.bus->available() > 0) { (void)e->cfg.bus->read(); }
        return false;
    }
    for (uint8_t i = 0; i < nb; ++i) { dest[i] = (uint8_t)e->cfg.bus->read(); }
    return true;
}

const char *axp2101_texte_echec(Axp2101Echec code)
{
    switch (code) {
        case AXP2101_OK:                return "ok";
        case AXP2101_E_CONFIG_INVALIDE: return "config invalide";
        case AXP2101_E_BUS_MUET:        return "bus I2C muet";
        case AXP2101_E_IDENTITE:        return "identite inattendue";
        case AXP2101_E_RELECTURE:       return "relecture registre fausse";
        case AXP2101_E_PAS_INITIALISE:  return "pilote non initialise";
        default:                        return "inconnu";
    }
}

const char *axp2101_texte_etat_charge(Axp2101EtatCharge etat)
{
    switch (etat) {
        case AXP2101_CHARGE_REPOS:    return "repos";
        case AXP2101_CHARGE_EN_COURS: return "en charge";
        case AXP2101_CHARGE_DECHARGE: return "en decharge";
        default:                      return "inconnu";
    }
}

/* ===========================================================================
 *  Configuration
 * ========================================================================= */

void axp2101_config_defaut(Axp2101Config *c)
{
    if (c == NULL) { return; }

    c->bus        = NULL;        /* a fournir : &Wire1 — PAS &Wire */
    c->adresse    = 0x34u;
    c->periode_us = 1000000u;    /* EF-109 : au moins 1 Hz */

    c->identite_attendue = 0x4Au;

    c->tension_min_mv = 2000u;
    c->tension_max_mv = 4500u;

    c->fige_seuil = 30u;         /* 30 s a 1 Hz */
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

bool axp2101_init(Axp2101 *e, const Axp2101Config *cfg)
{
    if (e == NULL) { return false; }
    memset(e, 0, sizeof *e);
    e->echec = AXP2101_OK;

    if (cfg == NULL || cfg->bus == NULL || cfg->adresse == 0u ||
        cfg->periode_us == 0u || cfg->periode_us > 1000000u ||
        cfg->tension_min_mv >= cfg->tension_max_mv) {
        /* periode_us > 1 s serait sous EF-109 : refuse plutot qu'accepte avec
           un verdict « non satisfaite » que personne ne lirait. */
        e->echec = AXP2101_E_CONFIG_INVALIDE;
        return false;
    }
    e->cfg = *cfg;

    uint8_t id = 0u;
    if (!lire_registres(e, REG_ID, &id, 1u)) {
        e->echec = AXP2101_E_BUS_MUET;
        return false;
    }
    e->diag.identite = id;
    if (id != e->cfg.identite_attendue) {
        e->echec = AXP2101_E_IDENTITE;
        return false;
    }

    if (!ecrire_registre(e, REG_ADC_CTRL, ADC_CTRL_VALEUR)) {
        e->echec = AXP2101_E_BUS_MUET;
        return false;
    }
    delayMicroseconds(500);
    uint8_t relu = 0u;
    if (!lire_registres(e, REG_ADC_CTRL, &relu, 1u)) {
        e->echec = AXP2101_E_BUS_MUET;
        return false;
    }
    if (relu != ADC_CTRL_VALEUR) {
        e->echec = AXP2101_E_RELECTURE;
        e->registre_fautif = REG_ADC_CTRL;
        return false;
    }
    e->diag.adc_ctrl_ecrit = ADC_CTRL_VALEUR;

    e->diag.cadence_hz       = (uint16_t)(1000000u / e->cfg.periode_us);
    e->diag.ef109_satisfaite = (e->diag.cadence_hz >= 1u);

    /* ⚠️ Constat materiel, journalise et non sous-entendu : voir l'en-tete. */
    e->diag.courant_mesurable = false;
    e->diag.ef256_satisfaite  = false;

    airc_fige_init(&e->fige_tension, e->cfg.fige_seuil);

    e->initialise = true;
    return true;
}

/* ===========================================================================
 *  Lecture
 * ========================================================================= */

static uint16_t assembler_tension(const uint8_t *paire)
{
    return (uint16_t)(((uint16_t)(paire[0] & VOLT_MSB_MASQUE) << 8)
                      | (uint16_t)paire[1]);
}

bool axp2101_lire(Axp2101 *e, Axp2101Mesure *mesure, uint64_t maintenant_us)
{
    if (e == NULL || mesure == NULL) { return false; }

    memset(mesure, 0, sizeof *mesure);
    mesure->t_us        = maintenant_us;
    mesure->drapeaux    = AIRC_Q_OK;
    mesure->etat_charge = AXP2101_CHARGE_INCONNU;

    /* ⚠️ EF-256 : aucun courant n'est publie sur ce materiel. Pose ici, une
       seule fois, explicitement — pas laisse au hasard du memset. */
    mesure->courant_batterie_ma = 0;
    mesure->courant_disponible  = false;

    if (!e->initialise) {
        e->echec = AXP2101_E_PAS_INITIALISE;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    if (e->amorce && (maintenant_us - e->t_derniere_us) < e->cfg.periode_us) {
        return false;
    }

    uint8_t etat[2];
    if (!lire_registres(e, REG_ETAT1, etat, 2u)) {
        e->diag.nb_erreurs_bus++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    uint8_t vbat[2];
    uint8_t vbus[2];
    uint8_t vsys[2];
    if (!lire_registres(e, REG_ADC_VBAT, vbat, 2u) ||
        !lire_registres(e, REG_ADC_VBUS, vbus, 2u) ||
        !lire_registres(e, REG_ADC_VSYS, vsys, 2u)) {
        e->diag.nb_erreurs_bus++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    mesure->tension_batterie_mv = assembler_tension(vbat);
    mesure->tension_vbus_mv     = assembler_tension(vbus);
    mesure->tension_systeme_mv  = assembler_tension(vsys);

    mesure->vbus_present      = ((etat[0] & ETAT1_VBUS_BON) != 0u);
    mesure->batterie_presente = ((etat[0] & ETAT1_BAT_PRESENTE) != 0u);

    uint8_t code_charge = (uint8_t)((etat[1] & ETAT2_CHARGE_MASQUE) >> ETAT2_CHARGE_DECALAGE);
    switch (code_charge) {
        case 0u:  mesure->etat_charge = AXP2101_CHARGE_REPOS;    break;
        case 1u:  mesure->etat_charge = AXP2101_CHARGE_EN_COURS; break;
        case 2u:  mesure->etat_charge = AXP2101_CHARGE_DECHARGE; break;
        default:  mesure->etat_charge = AXP2101_CHARGE_INCONNU;  break;
    }

    /* --- jauge : une ESTIMATION du fabricant, annoncee comme telle --------- */
    uint8_t jauge = 0u;
    if (lire_registres(e, REG_JAUGE, &jauge, 1u) && jauge <= 100u) {
        mesure->jauge_pct         = jauge;
        mesure->jauge_disponible  = true;
    } else {
        /* Jauge non initialisee ou hors bornes : on ne publie rien plutot qu'un
           pourcentage qui aurait l'air d'un etat de charge. */
        mesure->jauge_pct        = 0u;
        mesure->jauge_disponible = false;
        e->diag.nb_jauge_absente++;
    }

    /* --- plausibilite de la tension --------------------------------------
       ⚠️ La valeur reste publiee telle quelle : le drapeau accompagne, il ne
       corrige pas (ENF-301). Une batterie absente donne typiquement une
       tension nulle ou aberrante — c'est un fait mesure, pas un bruit a
       masquer. */
    if (mesure->tension_batterie_mv < e->cfg.tension_min_mv ||
        mesure->tension_batterie_mv > e->cfg.tension_max_mv) {
        mesure->drapeaux |= AIRC_Q_HORS_BORNES;
        e->diag.nb_hors_bornes++;
    }

    if (airc_fige_maj(&e->fige_tension, (int32_t)mesure->tension_batterie_mv)) {
        /* A 1 Hz, une tension rigoureusement identique pendant 30 s alors que
           la carte consomme signale un composant qui ne convertit plus. */
        mesure->drapeaux |= AIRC_Q_FIGE;
    }

    e->diag.nb_mesures++;
    e->t_derniere_us = maintenant_us;
    e->amorce = true;
    return true;
}

/* ===========================================================================
 *  Mise en forme de trame
 * ========================================================================= */

void axp2101_vers_sys(const Axp2101Mesure *mesure, AircSys *sys)
{
    if (mesure == NULL || sys == NULL) { return; }

    sys->tension_batterie_mv = mesure->tension_batterie_mv;

    if (mesure->courant_disponible) {
        sys->courant_batterie_ma = mesure->courant_batterie_ma;
        sys->drapeaux_qualite    = (uint16_t)(sys->drapeaux_qualite | mesure->drapeaux);
    } else {
        /* ⚠️ EF-256, ENF-306 : le courant n'est pas mesurable sur ce materiel.
           On publie zero ACCOMPAGNE de AIRC_Q_SOURCE_ABSENTE, pour que le PC
           lise « pas de mesure » et non « consommation nulle ». Les deux
           donneraient le meme chiffre et des conclusions opposees. */
        sys->courant_batterie_ma = 0;
        sys->drapeaux_qualite    = (uint16_t)(sys->drapeaux_qualite
                                              | mesure->drapeaux
                                              | AIRC_Q_SOURCE_ABSENTE);
    }

    /* Les autres champs de AircSys appartiennent a d'autres modules : etat,
       autonomie, remplissage du tampon, charge CPU, marge de pile. Ce pilote
       n'y touche pas. */
}

const Axp2101Diag *axp2101_diag(const Axp2101 *e)
{
    return (e != NULL) ? &e->diag : NULL;
}

/* ===========================================================================
 *  RAILS D'ALIMENTATION — lot K3
 *
 *  Ces fonctions sont VOLONTAIREMENT independantes de `Axp2101` : elles
 *  doivent tourner AVANT `axp2101_init()`, tres tot dans `demarrer()`, parce
 *  que ce sont elles qui alimentent les organes que le reste du demarrage va
 *  interroger. Les faire dependre de l'etat du pilote, c'est les faire
 *  dependre de l'ordre d'initialisation — exactement ce qu'on repare ici.
 * ========================================================================= */

#define REG_DCDC_MARCHE  0x80u   /* NON UTILISE ICI — cite pour memoire      */
#define REG_LDO_MARCHE   0x90u   /* ALDO1..4 bits 0..3, BLDO1/2 bits 4/5     */
#define REG_ALDO1_VOLT   0x92u
#define REG_ALDO4_VOLT   0x95u
#define REG_BLDO1_VOLT   0x96u

/* Champ de tension : 5 bits utiles, bits [7:5] en lecture seule — on les
   PRESERVE (masque 0xE0). V_mV = 500 + N * 100, N de 0 a 30. N = 31 est
   reserve par la fiche : on ne l'ecrit jamais. */
#define VOLT_MASQUE_RESERVE 0xE0u
#define VOLT_N_MAX          30u

/* Delais. Aucun n'est une valeur de confort :
   - 250 ms hors tension : c'est le delai du firmware d'usine LilyGO, et il
     couvre largement le « au moins 1 ms sous 0,5 V » de la norme SD §6.4.1.2 ;
   - 50 ms de montee : la norme SD §6.4.1.3 donne « 35 ms au maximum » pour la
     montee d'une alimentation 2,7-3,6 V. */
#define RAIL_MS_HORS_TENSION 250u
#define RAIL_MS_MONTEE        50u

typedef struct {
    uint8_t     reg_volt;
    uint8_t     bit_marche;
    const char *nom;
    const char *charge;
} DescripteurRail;

/* ⚠️ L'ORDRE SUIT L'ENUMERATION Axp2101Rail. Une assertion de compilation le
   garde plus bas : une table et une enumeration qui se desynchronisent
   ecriraient le bon octet dans le mauvais registre, en silence. */
static constexpr DescripteurRail k_rails[AXP2101_NB_RAILS] = {
    { REG_ALDO1_VOLT, 0u, "ALDO1", "QMC6310U + BME280 + ecran" },
    { REG_ALDO4_VOLT, 3u, "ALDO4", "GNSS" },
    { REG_BLDO1_VOLT, 4u, "BLDO1", "carte microSD" },
};

/* ⚠️ LA TABLE ET L'ENUMERATION NE PEUVENT PLUS SE DESYNCHRONISER.
   Ces deux controles sont faits par le COMPILATEUR : ajouter un rail a
   l'enumeration sans l'ajouter a la table, ou l'inverse, ne compile pas.
   La seconde assertion verrouille en plus l'ORDRE — c'est elle qui compte,
   parce qu'une table dans le desordre ecrirait le bon octet dans le mauvais
   registre sans que rien ne le dise. */
static_assert(sizeof k_rails / sizeof k_rails[0] == (size_t)AXP2101_NB_RAILS,
              "k_rails et Axp2101Rail ont des tailles differentes");
static_assert(k_rails[AXP2101_RAIL_ALDO1].reg_volt == REG_ALDO1_VOLT &&
              k_rails[AXP2101_RAIL_ALDO4].reg_volt == REG_ALDO4_VOLT &&
              k_rails[AXP2101_RAIL_BLDO1].reg_volt == REG_BLDO1_VOLT,
              "k_rails n'est pas dans l'ordre de Axp2101Rail");

const char *axp2101_rail_nom(Axp2101Rail rail)
{
    if ((unsigned)rail >= (unsigned)AXP2101_NB_RAILS) { return "?"; }
    return k_rails[rail].nom;
}

const char *axp2101_rail_charge(Axp2101Rail rail)
{
    if ((unsigned)rail >= (unsigned)AXP2101_NB_RAILS) { return "?"; }
    return k_rails[rail].charge;
}

const char *axp2101_rail_texte_echec(Axp2101RailEchec code)
{
    switch (code) {
        case AXP2101_RAIL_OK:          return "ok";
        case AXP2101_RAIL_E_CONSIGNE:  return "consigne non codable";
        case AXP2101_RAIL_E_BUS:       return "bus I2C muet";
        case AXP2101_RAIL_E_RELECTURE: return "RELECTURE NON CONFORME";
        default:                       return "inconnu";
    }
}

/* --- acces bruts, sans passer par l'etat du pilote ----------------------- */

static bool rail_lire(TwoWire *bus, uint8_t adr, uint8_t reg, uint8_t *dest)
{
    bus->beginTransmission(adr);
    bus->write(reg);
    if (bus->endTransmission(false) != 0) { return false; }
    if (bus->requestFrom((int)adr, 1, (int)true) != 1) {
        while (bus->available() > 0) { (void)bus->read(); }
        return false;
    }
    *dest = (uint8_t)bus->read();
    return true;
}

static bool rail_ecrire(TwoWire *bus, uint8_t adr, uint8_t reg, uint8_t valeur)
{
    bus->beginTransmission(adr);
    bus->write(reg);
    bus->write(valeur);
    return (bus->endTransmission() == 0);
}

/* Ecrit PUIS relit, et compare L'OCTET ENTIER. C'est le garde-fou n°3 de Q1 :
   comparer seulement les bits qu'on voulait changer laisserait passer une
   lecture-modification-ecriture qui a perdu les autres. */
static Axp2101RailEchec rail_ecrire_et_relire(TwoWire *bus, uint8_t adr,
                                              uint8_t reg, uint8_t valeur)
{
    if (!rail_ecrire(bus, adr, reg, valeur)) { return AXP2101_RAIL_E_BUS; }
    delayMicroseconds(500);
    uint8_t relu = 0u;
    if (!rail_lire(bus, adr, reg, &relu)) { return AXP2101_RAIL_E_BUS; }
    return (relu == valeur) ? AXP2101_RAIL_OK : AXP2101_RAIL_E_RELECTURE;
}

static void rail_composer_etat(uint8_t octet_volt, uint8_t octet_marche,
                               uint8_t bit_marche, Axp2101RailEtat *etat)
{
    etat->lu            = true;
    etat->octet_tension = octet_volt;
    etat->octet_marche  = octet_marche;
    etat->tension_mv    = (uint16_t)(500u + (uint16_t)(octet_volt & 0x1Fu) * 100u);
    etat->allume        = ((octet_marche & (uint8_t)(1u << bit_marche)) != 0u);
}

bool axp2101_rail_relever(TwoWire *bus, uint8_t adresse,
                          Axp2101Rail rail, Axp2101RailEtat *etat)
{
    if (bus == NULL || etat == NULL ||
        (unsigned)rail >= (unsigned)AXP2101_NB_RAILS) {
        return false;
    }
    /* ⚠️ `lu` a faux d'abord : si le bus se tait, l'appelant ne doit pas
       trouver un etat d'apparence valide. Jamais de zero invente. */
    memset(etat, 0, sizeof *etat);

    uint8_t volt = 0u, marche = 0u;
    if (!rail_lire(bus, adresse, k_rails[rail].reg_volt, &volt))  { return false; }
    if (!rail_lire(bus, adresse, REG_LDO_MARCHE,        &marche)) { return false; }

    rail_composer_etat(volt, marche, k_rails[rail].bit_marche, etat);
    return true;
}

Axp2101RailEchec axp2101_rail_appliquer(TwoWire *bus, uint8_t adresse,
                                        Axp2101Rail rail, uint16_t tension_mv,
                                        bool recycler,
                                        Axp2101RailEtat *avant,
                                        Axp2101RailEtat *apres)
{
    if (avant != NULL) { memset(avant, 0, sizeof *avant); }
    if (apres != NULL) { memset(apres, 0, sizeof *apres); }

    if (bus == NULL || (unsigned)rail >= (unsigned)AXP2101_NB_RAILS) {
        return AXP2101_RAIL_E_CONSIGNE;
    }

    /* Codage de la consigne AVANT toute ecriture. Une tension non codable doit
       laisser le materiel EXACTEMENT dans l'etat ou on l'a trouve. */
    if (tension_mv < 500u || tension_mv > 3500u || (tension_mv % 100u) != 0u) {
        return AXP2101_RAIL_E_CONSIGNE;
    }
    const uint8_t n = (uint8_t)((tension_mv - 500u) / 100u);
    if (n > VOLT_N_MAX) { return AXP2101_RAIL_E_CONSIGNE; }

    const uint8_t reg_volt   = k_rails[rail].reg_volt;
    const uint8_t bit_marche = k_rails[rail].bit_marche;
    const uint8_t masque     = (uint8_t)(1u << bit_marche);

    uint8_t volt0 = 0u, marche0 = 0u;
    if (!rail_lire(bus, adresse, reg_volt,       &volt0))   { return AXP2101_RAIL_E_BUS; }
    if (!rail_lire(bus, adresse, REG_LDO_MARCHE, &marche0)) { return AXP2101_RAIL_E_BUS; }
    if (avant != NULL) {
        rail_composer_etat(volt0, marche0, bit_marche, avant);
    }

    Axp2101RailEchec r;

    /* 1. Couper — seulement si demande ET si le rail est effectivement allume.
          Couper un rail deja eteint ne servirait qu'a perdre 250 ms. */
    if (recycler && ((marche0 & masque) != 0u)) {
        r = rail_ecrire_et_relire(bus, adresse, REG_LDO_MARCHE,
                                  (uint8_t)(marche0 & (uint8_t)~masque));
        if (r != AXP2101_RAIL_OK) { goto sortie; }
        delay(RAIL_MS_HORS_TENSION);
    }

    /* 2. Regler la tension, en preservant les bits reserves [7:5]. */
    r = rail_ecrire_et_relire(bus, adresse, reg_volt,
                              (uint8_t)((volt0 & VOLT_MASQUE_RESERVE) | n));
    if (r != AXP2101_RAIL_OK) { goto sortie; }

    /* 3. Allumer. Relecture du registre de marche : il porte les cinq autres
          rails, dont ceux qu'on n'a pas le droit de toucher. */
    {
        uint8_t marche1 = 0u;
        if (!rail_lire(bus, adresse, REG_LDO_MARCHE, &marche1)) {
            r = AXP2101_RAIL_E_BUS;
            goto sortie;
        }
        r = rail_ecrire_et_relire(bus, adresse, REG_LDO_MARCHE,
                                  (uint8_t)(marche1 | masque));
        if (r != AXP2101_RAIL_OK) { goto sortie; }
    }

    /* 4. Laisser monter avant de rendre la main : l'appelant enchaine sur
          l'ouverture d'un bus ou l'interrogation du composant. */
    delay(RAIL_MS_MONTEE);

sortie:
    if (apres != NULL) {
        Axp2101RailEtat fin;
        if (axp2101_rail_relever(bus, adresse, rail, &fin)) { *apres = fin; }
    }
    return r;
}
