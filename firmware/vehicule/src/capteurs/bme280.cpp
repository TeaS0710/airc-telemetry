/* ===========================================================================
 *  AI_RC — pilote BME280, implementation
 *
 *  La compensation entiere vient de la fiche Bosch BME280, revision 1.6, §4.2.3
 *  (« Compensation formulas in 32 bit / 64 bit fixed point »). Elle est
 *  reproduite ici sans modification de structure : c'est la reference, et une
 *  reecriture « plus lisible » serait une reecriture non verifiee.
 *  ========================================================================= */

#include "bme280.h"

#include <Arduino.h>
#include <string.h>   /* memset : mise a zero de l'etat a l'init, uniquement */

/* ---------------------------------------------------------------------------
 *  Registres — fiche Bosch BME280
 * ------------------------------------------------------------------------- */
#define REG_ID           0xD0u
#define REG_RESET        0xE0u
#define REG_ETAL_TP      0x88u   /* 26 octets : dig_T1..dig_P9, reserve, dig_H1 */
#define REG_ETAL_H       0xE1u   /* 7 octets  : dig_H2..dig_H6                  */
#define REG_CTRL_HUM     0xF2u
#define REG_STATUS       0xF3u
#define REG_CTRL_MEAS    0xF4u
#define REG_CONFIG       0xF5u
#define REG_DONNEES      0xF7u   /* 8 octets : P(3), T(3), H(2)                 */

#define RESET_MOTIF      0xB6u
#define STATUS_MESURE    0x08u   /* conversion en cours                         */
#define STATUS_ETAL      0x01u   /* copie des coefficients en cours             */

#define MODE_NORMAL      0x03u   /* conversions enchainees, separees par pause  */

/* Valeurs des mots bruts quand la voie n'a rien mesure (valeurs de reset de la
 * fiche). Les reconnaitre evite de compenser du vide et de publier une pression
 * qui a l'air d'une mesure. */
#define BRUT_ABSENT_20B  0x80000
#define BRUT_ABSENT_16B  0x8000

/* Facteurs de sur-echantillonnage, index = code registre. */
static const uint8_t k_osr_facteur[6] = { 0u, 1u, 2u, 4u, 8u, 16u };

/* Pauses entre conversions en mode normal, en microsecondes,
 * index = code registre config[7:5]. Fiche Bosch, t_standby. */
static const uint32_t k_pause_us[8] = {
    500u, 62500u, 125000u, 250000u, 500000u, 1000000u, 10000u, 20000u
};

/* ===========================================================================
 *  Acces au bus
 * ========================================================================= */

static bool ecrire_registre(Bme280 *e, uint8_t reg, uint8_t valeur)
{
    e->cfg.bus->beginTransmission(e->cfg.adresse);
    e->cfg.bus->write(reg);
    e->cfg.bus->write(valeur);
    return (e->cfg.bus->endTransmission() == 0);
}

static bool lire_registres(Bme280 *e, uint8_t reg, uint8_t *dest, uint8_t nb)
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

static bool ecrire_et_verifier(Bme280 *e, uint8_t reg, uint8_t valeur)
{
    if (!ecrire_registre(e, reg, valeur)) {
        e->echec = BME280_E_BUS_MUET;
        e->registre_fautif = reg;
        return false;
    }
    delayMicroseconds(200);
    uint8_t relu = 0u;
    if (!lire_registres(e, reg, &relu, 1u)) {
        e->echec = BME280_E_BUS_MUET;
        e->registre_fautif = reg;
        return false;
    }
    if (relu != valeur) {
        e->echec = BME280_E_RELECTURE;
        e->registre_fautif = reg;
        return false;
    }
    return true;
}

const char *bme280_texte_echec(Bme280Echec code)
{
    switch (code) {
        case BME280_OK:               return "ok";
        case BME280_E_CONFIG_INVALIDE: return "config invalide";
        case BME280_E_BUS_MUET:       return "bus I2C muet";
        case BME280_E_IDENTITE:       return "identite inattendue";
        case BME280_E_RELECTURE:      return "relecture registre fausse";
        case BME280_E_ETALONNAGE:     return "coefficients d'etalonnage absurdes";
        case BME280_E_PAS_INITIALISE: return "pilote non initialise";
        default:                      return "inconnu";
    }
}

/* ===========================================================================
 *  Configuration
 * ========================================================================= */

void bme280_config_defaut(Bme280Config *c)
{
    if (c == NULL) { return; }

    c->bus     = NULL;      /* a fournir : &Wire sur la T-Beam Supreme */
    c->adresse = 0x77u;

    /* Pression x16 : c'est la grandeur utile, et son bruit descend a ~1,5 Pa
       RMS, soit ~12 cm d'altitude (signaux.md §1).
       Temperature x2 : elle entre dans la compensation de P et de H, donc son
       bruit s'y propage — mais elle varie lentement.
       Humidite x1 : elle ne sert qu'a la correction de densite, ou son poids
       est de l'ordre du pour cent. */
    c->osr_pression    = BME280_OSR_X16;
    c->osr_temperature = BME280_OSR_X2;
    c->osr_humidite    = BME280_OSR_X1;

    c->filtre_iir_code = 0u;    /* ⚠️ ENF-301 — voir l'en-tete du .h */
    c->pause_code      = 0u;    /* 0,5 ms : cadence maximale */

    c->identite_attendue = 0x60u;
    c->fige_seuil        = 50u;   /* 5 s a 10 Hz */
}

uint32_t bme280_duree_cycle_us(uint8_t osr_t, uint8_t osr_p, uint8_t osr_h,
                               uint8_t pause_code)
{
    if (osr_t > 5u || osr_p > 5u || osr_h > 5u || pause_code > 7u) { return 0u; }

    /* Fiche Bosch §9.1, duree MAXIMALE d'une conversion, en millisecondes :
     *   t = 1,25 + 2,3 x osrs_t + (2,3 x osrs_p + 0,575) + (2,3 x osrs_h + 0,575)
     * Ecrite ici en microsecondes pour rester en entiers.
     * Avec T x2, P x16, H x1 :
     *   1250 + 4600 + (36800 + 575) + (2300 + 575) = 46 100 us
     * plus la pause de 500 us = 46 600 us, soit 21 Hz de cadence maximale.
     * EF-107 en demande 10 : la marge est d'un facteur 2. */
    uint32_t t = 1250u;
    if (osr_t != BME280_OSR_DESACTIVE) { t += 2300u * k_osr_facteur[osr_t]; }
    if (osr_p != BME280_OSR_DESACTIVE) { t += 2300u * k_osr_facteur[osr_p] + 575u; }
    if (osr_h != BME280_OSR_DESACTIVE) { t += 2300u * k_osr_facteur[osr_h] + 575u; }
    t += k_pause_us[pause_code];
    return t;
}

/* ===========================================================================
 *  Compensation — fiche Bosch, arithmetique entiere exclusivement
 * ========================================================================= */

/* Rend la temperature en centiemes de degre Celsius et renseigne t_fine, dont
 * la compensation de pression et d'humidite a besoin. */
static int32_t compenser_temperature(const Bme280Etalonnage *c, int32_t adc_T,
                                     int32_t *t_fine)
{
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)c->dig_T1 << 1)))
                    * ((int32_t)c->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)c->dig_T1))
                    * ((adc_T >> 4) - ((int32_t)c->dig_T1))) >> 12)
                    * ((int32_t)c->dig_T3)) >> 14;
    *t_fine = var1 + var2;
    return (*t_fine * 5 + 128) >> 8;
}

/* Rend la pression en Q24.8 pascals (valeur / 256 = Pa). Variante 64 bits de la
 * fiche : la variante 32 bits perd ~1 Pa, soit ~8 cm d'altitude — le meme ordre
 * de grandeur que la resolution qu'on cherche a exploiter. */
static uint32_t compenser_pression(const Bme280Etalonnage *c, int32_t adc_P,
                                   int32_t t_fine, bool *domaine_valide)
{
    int64_t var1 = ((int64_t)t_fine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)c->dig_P6;
    var2 = var2 + ((var1 * (int64_t)c->dig_P5) << 17);
    var2 = var2 + (((int64_t)c->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)c->dig_P3) >> 8)
         + ((var1 * (int64_t)c->dig_P2) << 12);
    var1 = ((((int64_t)1) << 47) + var1) * ((int64_t)c->dig_P1) >> 33;

    if (var1 == 0) {
        /* Division par zero de la fiche. Ce n'est pas « une pression de 0 Pa » :
           c'est l'absence de resultat, et c'est ce qu'on annonce. */
        *domaine_valide = false;
        return 0u;
    }
    *domaine_valide = true;

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)c->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)c->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)c->dig_P7) << 4);
    return (uint32_t)p;
}

/* Rend l'humidite en Q22.10 %HR (valeur / 1024 = %HR).
 * `ecrete` signale que l'ecretage du modele Bosch s'est declenche : la sortie
 * est alors une BORNE, pas une mesure. */
static uint32_t compenser_humidite(const Bme280Etalonnage *c, int32_t adc_H,
                                   int32_t t_fine, bool *ecrete)
{
    int32_t v = t_fine - 76800;
    v = (((((adc_H << 14) - (((int32_t)c->dig_H4) << 20)
            - (((int32_t)c->dig_H5) * v)) + 16384) >> 15)
         * (((((((v * ((int32_t)c->dig_H6)) >> 10)
               * (((v * ((int32_t)c->dig_H3)) >> 11) + 32768)) >> 10)
             + 2097152) * ((int32_t)c->dig_H2) + 8192) >> 14));
    v = v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)c->dig_H1)) >> 4);

    *ecrete = false;
    if (v < 0)          { v = 0;         *ecrete = true; }
    if (v > 419430400)  { v = 419430400; *ecrete = true; }  /* 100 %HR en Q22.10 */
    return (uint32_t)(v >> 12);
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

static bool lire_etalonnage(Bme280 *e)
{
    uint8_t tp[26];
    uint8_t h[7];

    if (!lire_registres(e, REG_ETAL_TP, tp, 26u)) { return false; }
    if (!lire_registres(e, REG_ETAL_H,  h,  7u))  { return false; }

    Bme280Etalonnage *c = &e->etal;
    c->dig_T1 = (uint16_t)((uint16_t)tp[0]  | ((uint16_t)tp[1]  << 8));
    c->dig_T2 = (int16_t) ((uint16_t)tp[2]  | ((uint16_t)tp[3]  << 8));
    c->dig_T3 = (int16_t) ((uint16_t)tp[4]  | ((uint16_t)tp[5]  << 8));
    c->dig_P1 = (uint16_t)((uint16_t)tp[6]  | ((uint16_t)tp[7]  << 8));
    c->dig_P2 = (int16_t) ((uint16_t)tp[8]  | ((uint16_t)tp[9]  << 8));
    c->dig_P3 = (int16_t) ((uint16_t)tp[10] | ((uint16_t)tp[11] << 8));
    c->dig_P4 = (int16_t) ((uint16_t)tp[12] | ((uint16_t)tp[13] << 8));
    c->dig_P5 = (int16_t) ((uint16_t)tp[14] | ((uint16_t)tp[15] << 8));
    c->dig_P6 = (int16_t) ((uint16_t)tp[16] | ((uint16_t)tp[17] << 8));
    c->dig_P7 = (int16_t) ((uint16_t)tp[18] | ((uint16_t)tp[19] << 8));
    c->dig_P8 = (int16_t) ((uint16_t)tp[20] | ((uint16_t)tp[21] << 8));
    c->dig_P9 = (int16_t) ((uint16_t)tp[22] | ((uint16_t)tp[23] << 8));
    /* tp[24] est reserve */
    c->dig_H1 = tp[25];

    c->dig_H2 = (int16_t)((uint16_t)h[0] | ((uint16_t)h[1] << 8));
    c->dig_H3 = h[2];
    /* dig_H4 et dig_H5 se partagent l'octet h[3] : 12 bits chacun, l'un sur les
       4 bits de poids faible, l'autre sur les 4 de poids fort. C'est la
       disposition de la fiche, et une erreur ici donne une humidite plausible
       et fausse — donc une densite d'air fausse au pour cent. */
    c->dig_H4 = (int16_t)(((int16_t)(int8_t)h[3] << 4) | (int16_t)(h[4] & 0x0Fu));
    c->dig_H5 = (int16_t)(((int16_t)(int8_t)h[5] << 4) | (int16_t)(h[4] >> 4));
    c->dig_H6 = (int8_t)h[6];

    /* Controle de vraisemblance : dig_T1 et dig_P1 sont des gains, jamais nuls
       sur une puce etalonnee. A zero, toute la compensation s'effondre sans
       rien signaler — et une pression fausse fait une densite fausse, donc une
       trainee fausse. */
    if (c->dig_T1 == 0u || c->dig_P1 == 0u) { return false; }
    return true;
}

bool bme280_init(Bme280 *e, const Bme280Config *cfg)
{
    if (e == NULL) { return false; }
    memset(e, 0, sizeof *e);
    e->echec = BME280_OK;

    if (cfg == NULL || cfg->bus == NULL || cfg->adresse == 0u ||
        cfg->osr_pression > 5u || cfg->osr_temperature > 5u ||
        cfg->osr_humidite > 5u || cfg->filtre_iir_code > 7u ||
        cfg->pause_code > 7u) {
        e->echec = BME280_E_CONFIG_INVALIDE;
        return false;
    }
    /* La temperature n'est pas optionnelle : elle entre dans la compensation de
       la pression ET de l'humidite. La desactiver rendrait les deux autres
       voies fausses sans les rendre absentes. */
    if (cfg->osr_temperature == BME280_OSR_DESACTIVE) {
        e->echec = BME280_E_CONFIG_INVALIDE;
        return false;
    }
    e->cfg = *cfg;

    uint8_t id = 0u;
    if (!lire_registres(e, REG_ID, &id, 1u)) {
        e->echec = BME280_E_BUS_MUET;
        return false;
    }
    e->diag.identite = id;
    if (id != e->cfg.identite_attendue) {
        e->echec = BME280_E_IDENTITE;
        return false;
    }

    if (!ecrire_registre(e, REG_RESET, RESET_MOTIF)) {
        e->echec = BME280_E_BUS_MUET;
        return false;
    }
    delay(5);

    /* Attente bornee de la fin de copie des coefficients. Bornee et non
       infinie : une attente sans borne dans une init est une panne qui ne se
       diagnostique pas. */
    for (int i = 0; i < 50; ++i) {
        uint8_t st = 0u;
        if (!lire_registres(e, REG_STATUS, &st, 1u)) {
            e->echec = BME280_E_BUS_MUET;
            return false;
        }
        if ((st & STATUS_ETAL) == 0u) { break; }
        delay(2);
    }

    if (!lire_etalonnage(e)) {
        e->echec = BME280_E_ETALONNAGE;
        return false;
    }

    /* ⚠️ Ordre impose par la fiche : ctrl_hum n'est pris en compte qu'apres une
       ecriture de ctrl_meas. L'ecrire apres serait sans effet — et l'humidite
       resterait desactivee en silence. */
    e->diag.ctrl_hum_ecrit  = (uint8_t)(e->cfg.osr_humidite & 0x07u);
    e->diag.config_ecrit    = (uint8_t)(((uint8_t)(e->cfg.pause_code & 0x07u) << 5)
                                      | ((uint8_t)(e->cfg.filtre_iir_code & 0x07u) << 2));
    e->diag.ctrl_meas_ecrit = (uint8_t)(((uint8_t)(e->cfg.osr_temperature & 0x07u) << 5)
                                      | ((uint8_t)(e->cfg.osr_pression & 0x07u) << 2)
                                      | MODE_NORMAL);

    if (!ecrire_registre(e, REG_CTRL_HUM, e->diag.ctrl_hum_ecrit)) {
        e->echec = BME280_E_BUS_MUET;
        return false;
    }
    if (!ecrire_et_verifier(e, REG_CONFIG,    e->diag.config_ecrit))    { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL_MEAS, e->diag.ctrl_meas_ecrit)) { return false; }
    /* Relecture de ctrl_hum SEULEMENT maintenant : avant l'ecriture de
       ctrl_meas, la valeur n'est pas encore adoptee par le capteur. */
    {
        uint8_t relu = 0u;
        if (!lire_registres(e, REG_CTRL_HUM, &relu, 1u)) {
            e->echec = BME280_E_BUS_MUET;
            return false;
        }
        if (relu != e->diag.ctrl_hum_ecrit) {
            e->echec = BME280_E_RELECTURE;
            e->registre_fautif = REG_CTRL_HUM;
            return false;
        }
    }

    e->diag.duree_cycle_us = bme280_duree_cycle_us(e->cfg.osr_temperature,
                                                   e->cfg.osr_pression,
                                                   e->cfg.osr_humidite,
                                                   e->cfg.pause_code);
    e->diag.cadence_max_hz = (e->diag.duree_cycle_us > 0u)
                           ? (uint16_t)(1000000u / e->diag.duree_cycle_us)
                           : 0u;
    e->diag.ef107_satisfaite     = (e->diag.cadence_max_hz >= 10u);
    e->diag.filtre_embarque_actif = (e->cfg.filtre_iir_code != 0u);

    airc_fige_init(&e->fige_pression, e->cfg.fige_seuil);

    e->initialise = true;
    return true;
}

/* ===========================================================================
 *  Lecture
 * ========================================================================= */

bool bme280_lire(Bme280 *e, Bme280Mesure *mesure, uint64_t maintenant_us)
{
    if (e == NULL || mesure == NULL) { return false; }

    memset(mesure, 0, sizeof *mesure);
    mesure->t_us     = maintenant_us;
    mesure->drapeaux = AIRC_Q_OK;

    if (!e->initialise) {
        e->echec = BME280_E_PAS_INITIALISE;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    /* Cadencement : tant qu'un cycle complet ne s'est pas ecoule, la puce
       rendrait la MEME conversion. La republier ferait croire a une cadence qui
       n'existe pas — et le PC calculerait des derivees sur des points qui ne
       sont pas des mesures distinctes. */
    if (e->amorce && (maintenant_us - e->t_derniere_us) < e->diag.duree_cycle_us) {
        return false;
    }

    uint8_t d[8];
    if (!lire_registres(e, REG_DONNEES, d, 8u)) {
        e->diag.nb_erreurs_bus++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        return false;
    }

    int32_t adc_p = (int32_t)(((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4)
                              | ((uint32_t)d[2] >> 4));
    int32_t adc_t = (int32_t)(((uint32_t)d[3] << 12) | ((uint32_t)d[4] << 4)
                              | ((uint32_t)d[5] >> 4));
    int32_t adc_h = (int32_t)(((uint32_t)d[6] << 8) | (uint32_t)d[7]);

    /* Les mots BRUTS sont conserves quoi qu'il arrive (EF-108, ENF-301). */
    mesure->adc_pression    = adc_p;
    mesure->adc_temperature = adc_t;
    mesure->adc_humidite    = adc_h;

    /* Voie qui n'a rien mesure : valeur de reset. Compenser cela donnerait une
       pression et une temperature parfaitement plausibles, issues de rien. */
    if (adc_t == BRUT_ABSENT_20B || adc_p == BRUT_ABSENT_20B ||
        adc_h == BRUT_ABSENT_16B) {
        e->diag.nb_sorties_absentes++;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
        e->t_derniere_us = maintenant_us;
        e->amorce = true;
        return false;
    }

    int32_t t_fine = 0;
    int32_t t_cdeg = compenser_temperature(&e->etal, adc_t, &t_fine);

    bool p_valide = false;
    uint32_t p_q248 = compenser_pression(&e->etal, adc_p, t_fine, &p_valide);

    bool h_ecrete = false;
    uint32_t h_q2210 = compenser_humidite(&e->etal, adc_h, t_fine, &h_ecrete);

    mesure->temperature_cdeg = (int16_t)t_cdeg;

    if (p_valide) {
        /* Q24.8 -> pascals, arrondi au plus proche. */
        mesure->pression_pa = (int32_t)((p_q248 + 128u) / 256u);
    } else {
        mesure->pression_pa = 0;
        mesure->drapeaux |= AIRC_Q_SOURCE_ABSENTE;
    }

    /* Q22.10 de %HR -> pour mille de %HR (1000 = 100 %HR, bme280.h:159).
     *
     * CALCUL, pas intuition :
     *   h_q2210 est en Q22.10 de POUR-CENT  ->  %HR = h_q2210 / 1024
     *   le champ vaut 1000 pour 100 %HR      ->  pmille = %HR x 10
     *   donc  pmille = h_q2210 x 10 / 1024.
     *
     * Verification aux bornes, avec l'arrondi au plus proche (+512) :
     *      0 %HR ->      0 -> (0 x 10 + 512) / 1024          =    0   OK
     *     20 %HR ->  20480 -> (204800 + 512) / 1024          =  200   OK
     *     50 %HR ->  51200 -> (512000 + 512) / 1024          =  500   OK
     *     66 %HR ->  67584 -> (675840 + 512) / 1024          =  660   OK
     *    100 %HR -> 102400 -> (1024000 + 512) / 1024         = 1000   OK
     *
     * Le maximum, 1000, tient largement dans uint16_t — l'ancienne formule
     * (x 1000) donnait 34464 apres repliement a 100 %HR, et une valeur
     * PLAUSIBLE mais fausse entre 65,536 et 66,536 %HR. 102400 x 10 tient
     * sur 32 bits (1 024 000 << 4 294 967 295), pas de debordement
     * intermediaire. */
    mesure->humidite_pmille = (uint16_t)(((uint32_t)h_q2210 * 10u + 512u) / 1024u);
    if (h_ecrete) {
        e->diag.nb_ecretages_humidite++;
        mesure->drapeaux |= AIRC_Q_HORS_BORNES;
    }

    if (airc_fige_maj(&e->fige_pression, mesure->pression_pa)) {
        mesure->drapeaux |= AIRC_Q_FIGE;
    }

    e->diag.nb_mesures++;
    if ((mesure->drapeaux & AIRC_Q_HORS_BORNES) != 0u) { e->diag.nb_hors_bornes++; }

    e->t_derniere_us = maintenant_us;
    e->amorce = true;
    return true;
}

/* ===========================================================================
 *  Mise en forme de trame
 * ========================================================================= */

void bme280_vers_env(const Bme280Mesure *mesure, uint64_t origine_run_us,
                     int32_t vitesse_sol_mms, AircEnv *env)
{
    if (mesure == NULL || env == NULL) { return; }

    /* t0 relatif sur 32 bits : le repliement au-dela de 71 minutes est prevu
       par le protocole, les battements portent l'horodatage absolu. */
    uint64_t delta = (mesure->t_us >= origine_run_us)
                   ? (mesure->t_us - origine_run_us) : 0u;
    env->t0_us = (uint32_t)delta;

    env->pression_pa      = mesure->pression_pa;
    env->temperature_cdeg = mesure->temperature_cdeg;
    env->humidite_pmille  = mesure->humidite_pmille;
    env->reserve          = 0u;
    env->drapeaux_qualite = 0u;

    /* Les drapeaux du controle de plausibilite s'AJOUTENT a ceux du pilote :
       une source absente signalee par le pilote ne doit pas disparaitre parce
       que les bornes physiques, elles, sont respectees. */
    env->drapeaux_qualite = (uint16_t)(mesure->drapeaux
                                       | airc_verifier_env(env, vitesse_sol_mms));
}

const Bme280Etalonnage *bme280_etalonnage(const Bme280 *e)
{
    return (e != NULL) ? &e->etal : NULL;
}

const Bme280Diag *bme280_diag(const Bme280 *e)
{
    return (e != NULL) ? &e->diag : NULL;
}
