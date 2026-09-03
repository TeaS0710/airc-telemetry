/* ===========================================================================
 *  AI_RC — detections embarquees
 *
 *  CDC rev. G : EF-401 a EF-411, EF-204, EF-612d, EF-906, ENF-301, ENF-303,
 *               ENF-306, EX-11, EX-12.
 *
 *  ---------------------------------------------------------------------------
 *  CE QUI VIT ICI, ET POURQUOI
 *
 *  decoupage.md §2 : une fonction va a bord si et seulement si elle a besoin
 *  du PLEIN DEBIT, doit SURVIVRE A LA PERTE DU LIEN, ou doit HORODATER A LA
 *  SOURCE. Les trois criteres se rejoignent ici :
 *
 *    - un impact est une marche d'UN echantillon a 4 kHz : la radio, qui porte
 *      25 Hz, ne le verra jamais ;
 *    - a 400 m derriere une carrosserie, le lien tombe — ce qui doit rester
 *      vrai est a bord ;
 *    - un evenement date par le PC est faux de 20 a 60 ms, soit 2 a 6 m a
 *      97 m/s.
 *
 *  ---------------------------------------------------------------------------
 *  CE QUI N'EST PAS ICI — CDC EF-411 et EX-12
 *
 *  Ce module publie des GRANDEURS et des FAITS DATES. Il ne conclut jamais.
 *  Il ne dit pas « l'ESC a decroche » : il dit « l'acceleration longitudinale
 *  a chute de 480 mg en 60 ms a t = 3,214 s, depuis un sommet de 1900 mg, hors
 *  domaine de freinage » — et il joint la liste des causes qu'il ne peut pas
 *  departager (EF-612d). L'interpretation change sans reflasher ; la mesure,
 *  elle, est definitive.
 *
 *  ---------------------------------------------------------------------------
 *  RAPPORT A LA DONNEE BRUTE — CDC ENF-301 et ENF-303
 *
 *  Ce module est un CONSOMMATEUR, pas le chemin d'acquisition. Il ne modifie
 *  aucune valeur, n'en borne aucune, n'en ecrase aucune : les echantillons
 *  bruts partent au log tels quels, en unites capteur (EF-108), avec leurs
 *  drapeaux de qualite.
 *
 *  Un seul detecteur applique une moyenne — celui de l'encoche de puissance —
 *  et il le fait sur SA PROPRE COPIE, jamais sur la voie. La raison est
 *  physique et elle est chiffree au §5 de ce fichier. ⚠️ Aucun controle de
 *  vitesse de variation n'est applique nulle part sur les voies inertielles
 *  (ENF-303) : un impact reel passe de 1 g a 16 g en un echantillon.
 *
 *  ---------------------------------------------------------------------------
 *  CONTEXTE D'EXECUTION
 *
 *  Ce module vit dans le contexte ① (coeur 1, temps reel). Il est
 *  MONO-CONTEXTE : alimentation et vidange de la file d'evenements se font
 *  depuis le meme coeur. Il ne contient donc aucune synchronisation, et n'en
 *  a pas besoin. C'est l'appelant qui pousse ensuite les evenements vidanges
 *  dans le tampon circulaire sans verrou vers le coeur 0.
 *
 *  Aucun acces materiel, aucune horloge lue, aucune allocation, aucun
 *  flottant : il se compile et se teste sur PC (CDC §6.1).
 *  ========================================================================= */

#ifndef AIRC_DETECTIONS_H
#define AIRC_DETECTIONS_H

#include <stdint.h>
#include <stdbool.h>

#include "airc_trames.h"
#include "etats.h"

/* ===========================================================================
 *  1. VALEURS SENTINELLES
 *
 *  Une detection publie parfois une valeur qu'elle n'a pas pu mesurer — par
 *  exemple le roulis quand l'estimateur d'attitude embarque n'est pas encore
 *  converge. Elle publie alors une SENTINELLE explicite, jamais un zero qui
 *  se lirait comme « a plat » (CDC ENF-306).
 * ========================================================================= */
#define DET_VALEUR_INDISPONIBLE   (-2147483647 - 1)      /* INT32_MIN */
#define DET_DECLENCHEUR_LIGNE     (-2147483647)          /* INT32_MIN + 1 */

/* ===========================================================================
 *  2. LA PRIMITIVE DE CONFIRMATION — CDC EF-409
 *
 *  « Toute detection DOIT exiger N confirmations consecutives (N configurable)
 *    et disposer d'une hysteresis DISTINCTE au retour. »
 *
 *  Deux garde-fous, pas un :
 *    - N echantillons consecutifs, jamais un seul  -> tue le pic isole ;
 *    - un seuil de retour DIFFERENT du seuil d'aller -> tue le battement
 *      autour du seuil, qui produirait une rafale d'evenements pour un seul
 *      phenomene.
 *
 *  Une alerte qui crie faux une fois est ignoree pour toujours
 *  (robustesse.md §5.2). Ces deux mecanismes sont la seule chose qui separe
 *  une detection utile d'une detection qu'on finit par couper.
 * ========================================================================= */

typedef enum {
    DET_SENS_SUPERIEUR = 0,   /* actif quand valeur >= seuil */
    DET_SENS_INFERIEUR = 1    /* actif quand valeur <= seuil */
} SensSeuil;

typedef enum {
    DET_RIEN       = 0,
    DET_ACTIVATION = 1,       /* franchissement confirme */
    DET_RETOUR     = 2        /* retour au calme confirme */
} TransitionSeuil;

typedef struct {
    int32_t  seuil;
    int32_t  seuil_retour;
    uint16_t n_actif;         /* confirmations exigees a l'aller */
    uint16_t n_retour;        /* confirmations exigees au retour (distinctes) */
    uint16_t compteur;
    uint8_t  sens;            /* SensSeuil */
    bool     actif;
} DetecteurSeuil;

void detecteur_seuil_init(DetecteurSeuil *d, int32_t seuil, int32_t seuil_retour,
                          uint16_t n_actif, uint16_t n_retour, SensSeuil sens);

/* Consomme un echantillon. Rend la transition CONFIRMEE, ou DET_RIEN. */
TransitionSeuil detecteur_seuil_maj(DetecteurSeuil *d, int32_t valeur);

/* ===========================================================================
 *  3. EVENEMENT PRODUIT — CDC EF-410
 *
 *  « Toute detection DOIT journaliser les valeurs qui l'ont declenchee, afin
 *    d'etre rejugee apres coup. »
 *
 *  D'ou les trois champs numeriques, remplis pour CHAQUE evenement, sans
 *  exception. Leur signification par type est documentee dans detections.cpp,
 *  en tete de chaque detecteur, et reproduite dans le tableau ci-dessous.
 *
 *  ┌─────────────────────┬──────────────────┬──────────────────┬────────────┐
 *  │ type                │ valeur_a         │ valeur_b         │ seuil      │
 *  ├─────────────────────┼──────────────────┼──────────────────┼────────────┤
 *  │ DEBUT_RUN           │ a_long (mg)      │ vitesse (mm/s)   │ seuil ou   │
 *  │                     │                  │                  │ _LIGNE     │
 *  │ FIN_RUN             │ vitesse (mm/s)   │ duree (ms), 0 si │ idem       │
 *  │                     │                  │ franchissement   │            │
 *  │ IMPACT              │ ‖f‖ crete (mg)   │ ‖f‖ a l'instant  │ seuil (mg) │
 *  │ DECOLLAGE           │ ‖f‖ min (mg)     │ duree (us)       │ seuil (mg) │
 *  │ ATTERRISSAGE        │ ‖f‖ (mg)         │ duree vol (us)   │ seuil (mg) │
 *  │ TONNEAU             │ ∫lacet (mdeg)    │ |roulis| (mdeg)  │ gabarit    │
 *  │                     │                  │ ou INDISPONIBLE  │            │
 *  │ ECRETAGE            │ axes (bits x,y,z)│ |composante| max │ ecretage   │
 *  │ FIX_PERDU           │ nb satellites    │ 0=perte 1=retour │ sat. min   │
 *  │ DEFAUT_SYS          │ masque DET_DEF_* │ valeur mesuree   │ seuil      │
 *  │ ENCOCHE_PUISSANCE   │ chute (mg)       │ duree (us)       │ sommet(mg) │
 *  └─────────────────────┴──────────────────┴──────────────────┴────────────┘
 * ========================================================================= */

typedef struct {
    /* Horodatage ABSOLU en microsecondes (CDC ENF-106). La conversion en
     * relatif au debut de run appartient au journal, qui seul connait
     * l'origine. */
    uint64_t horodatage_us;
    uint8_t  type;              /* AircTypeEvenement */
    uint8_t  gravite;           /* 0 info, 1 advisory, 2 caution, 3 warning */
    uint16_t drapeaux_qualite;  /* AIRC_Q_* de l'echantillon declencheur */
    int32_t  valeur_a;
    int32_t  valeur_b;
    int32_t  seuil;
} DetectionEvenement;

/* Profondeur de la file interne. 16 evenements : un run de speedrun en produit
 * typiquement 3 a 6 (debut, fin, quelques ecretages). 16 absorbe une rafale
 * pathologique sans jamais allouer. Puissance de deux pour un modulo gratuit. */
#define DET_FILE_EVENEMENTS  16u

/* ===========================================================================
 *  4. DEFAUTS SYSTEME — CDC EF-406
 *
 *  Un masque de bits, publie dans `valeur_a` de l'evenement DEFAUT_SYS. Un
 *  bit par cause : plusieurs defauts simultanes se lisent d'un coup, et
 *  l'ajout d'une cause ne casse aucun decodeur existant.
 * ========================================================================= */
#define DET_DEF_SD_ABSENTE AIRC_DEF_SD_ABSENTE
#define DET_DEF_SD_SATUREE AIRC_DEF_SD_SATUREE
#define DET_DEF_SOUS_TENSION AIRC_DEF_SOUS_TENSION
#define DET_DEF_CAPTEUR_MUET AIRC_DEF_CAPTEUR_MUET
#define DET_DEF_TAMPON_SATURE AIRC_DEF_TAMPON_SATURE
#define DET_DEF_AUTONOMIE_BASSE AIRC_DEF_AUTONOMIE_BASSE  /* CDC EF-257 */
#define DET_DEF_AUTONOMIE_INCONNUE AIRC_DEF_AUTONOMIE_INCONNUE  /* estimation impossible, dite */
#define DET_DEF_CHARGE_CPU AIRC_DEF_CHARGE_CPU  /* CDC ENF-103 : <= 30 % */
/* ⚠️ Leve par `principal.cpp`, PAS par la table de seuils de ce module (defaut
 * D14) : une demande de changement de mode radio n'a pas pu etre deposee. Ce
 * n'est pas une grandeur mesuree qui franchit un seuil, c'est un renoncement
 * ponctuel — il n'a donc ni hysteresis ni retour a la normale. */
#define DET_DEF_DEMANDE_MODE_PERDUE AIRC_DEF_DEMANDE_MODE_PERDUE
/* ⚠️ Leve par `principal.cpp` egalement (defaut D2) : le mode radio courant
 * DEMANDE au canal plus de temps d'antenne que son plafond n'en accorde. Le
 * gestionnaire refusera donc des trames periodiques, et la cadence exigee par
 * EF-302 ne sera pas tenue — alors meme que l'occupation MESUREE, elle, restera
 * sous le plafond et paraitra saine. C'est un defaut de DIMENSIONNEMENT : il
 * est connu des l'initialisation du mode, il n'attend pas de le constater. */
#define DET_DEF_BUDGET_RADIO AIRC_DEF_BUDGET_RADIO
/* Cadence d'acquisition effective trop basse devant celle que le capteur
   annonce produire. Voir AIRC_DEF_CADENCE_DEGRADEE dans le noyau partage. */
#define DET_DEF_CADENCE_DEGRADEE AIRC_DEF_CADENCE_DEGRADEE

/* Nombre de causes surveillees PAR SEUIL dans ce module. Les bits leves
 * ailleurs (DET_DEF_DEMANDE_MODE_PERDUE) n'en font pas partie et ne consomment
 * pas de detecteur. */
/* ⚠️ 9 depuis le 2 septembre 2026 (ajout de CADENCE_DEGRADEE). Ce nombre
 * dimensionne le tableau des detecteurs a hysteresis : l'oublier fait echouer
 * la compilation, ce qui est le comportement voulu — un defaut declare mais
 * sans detecteur serait un defaut qui ne se leve jamais. */
#define DET_NB_DEFAUTS              9u

const char *detections_nom_defaut(uint16_t bit_defaut);

/* ===========================================================================
 *  5. ENCOCHE DE PUISSANCE — CDC EF-612d
 *
 *  ⚠️ CETTE DETECTION EST DEFINIE PAR CE QU'ELLE REFUSE DE DIRE.
 *
 *  Elle date une chute rapide de l'acceleration longitudinale hors freinage,
 *  et publie l'instant, l'amplitude et la duree de transition. Elle
 *  N'ATTRIBUE AUCUNE CAUSE — parce qu'en phase A, aucune mesure disponible ne
 *  permet de departager :
 *
 *      - une desynchronisation d'ESC
 *      - une levee de gaz du pilote
 *      - un repli thermique d'un controleur
 *      - une perte d'adherence
 *
 *  Sans la commande des gaz (phase B), les quatre produisent exactement le
 *  meme evenement, date et plausible. C'est ce qui a fait couper EF-612b
 *  (CDC §2.6) : l'indice cense discriminer se refutait lui-meme.
 *
 *  La liste ci-dessous EST le contenu informatif manquant, et elle est publiee
 *  comme telle.
 * ========================================================================= */
#define DET_ENCOCHE_CAUSE_DESYNC_ESC        0x01u
#define DET_ENCOCHE_CAUSE_LEVEE_GAZ         0x02u
#define DET_ENCOCHE_CAUSE_REPLI_THERMIQUE   0x04u
#define DET_ENCOCHE_CAUSE_PERTE_ADHERENCE   0x08u
#define DET_NB_CAUSES_ENCOCHE               4u

/* Masque des causes que l'instrumentation presente NE PERMET PAS de
 * departager, etant donne les sources declarees au registre.
 *
 * `sources_presentes` est le masque de l'en-tete de run (CDC EX-08), tel que
 * `airc_registre_masque` le construit.
 *
 * En phase A — carte seule — la reponse est invariablement les QUATRE causes :
 * aucune source embarquee ne discrimine. La fonction prend quand meme le
 * masque en argument, parce qu'en phase B la commande des gaz ecartera
 * DET_ENCOCHE_CAUSE_LEVEE_GAZ, et que ce jour-la rien d'autre ne devra
 * changer (CDC EX-03). */
uint8_t detections_encoche_causes_indepartageables(uint16_t sources_presentes);

const char *detections_nom_cause_encoche(uint8_t bit_cause);

/* ===========================================================================
 *  6. TERRAIN — CDC EF-902, EF-906
 *
 *  « La detection de franchissement de ligne DOIT se faire sur la GEOMETRIE
 *    DECLAREE, jamais par une heuristique de trajectoire. »
 *
 *  Une ligne est un point, un cap et une largeur. Les sinus et cosinus du cap
 *  ainsi que l'echelle metrique locale sont PRECALCULES au chargement du
 *  terrain, hors temps reel : aucune fonction trigonometrique n'existe dans le
 *  chemin rapide.
 * ========================================================================= */
typedef struct {
    bool    definie;
    int32_t latitude_udeg;
    int32_t longitude_udeg;
    int32_t cos_cap_x10000;      /* cos et sin du cap de la LIGNE */
    int32_t sin_cap_x10000;
    int32_t demi_largeur_mm;     /* moitie de `largeur_cm` du fichier terrain */
    /* Longueur d'un microdegre de longitude a cette latitude, en centiemes de
     * millimetre : 111319,49 mm par millidegre... soit 111,31949 mm par
     * microdegre a l'equateur, multiplie par cos(latitude).
     * Precalcule une fois : x100 pour garder le centieme de millimetre. */
    int32_t centieme_mm_par_udeg_lon;
} TerrainLigne;

typedef struct {
    bool         charge;
    TerrainLigne depart;
    TerrainLigne arrivee;
} DetectionsTerrain;

/* Constante d'echelle en latitude : 111,31949 mm par microdegre, exprimee en
 * centiemes de millimetre. Calcul : circonference meridienne WGS84 /
 * 360 deg = 111 319,49 m/deg = 111,31949 mm/udeg -> 11132 centiemes de mm.
 * Invariante avec la latitude, contrairement a la longitude. */
#define DET_CENTIEME_MM_PAR_UDEG_LAT  11132

/* Aide de preparation : remplit les champs precalcules d'une ligne a partir
 * des donnees brutes du fichier terrain. ⚠️ A appeler HORS temps reel — elle
 * est la seule fonction du module a manipuler des cosinus, et l'appelant les
 * fournit deja calcules pour eviter d'imposer <math.h> au coeur 1. */
void detections_ligne_definir(TerrainLigne *ligne,
                              int32_t latitude_udeg, int32_t longitude_udeg,
                              int32_t cos_cap_x10000, int32_t sin_cap_x10000,
                              int32_t cos_latitude_x10000,
                              int32_t largeur_cm);

/* ===========================================================================
 *  7. REGLAGES — CDC EX-11 : aucune valeur en dur qui devrait etre configurable
 * ========================================================================= */
typedef struct {
    /* --- cadences REELLES, relues, jamais supposees — CDC EF-101c ---------
     * Elles servent a convertir des DUREES configurees (« 50 ms de
     * decollage ») en NOMBRES D'ECHANTILLONS. Changer une cadence sans
     * changer ces durees doit rester sans effet sur le comportement : c'est
     * exactement ce que ce calcul garantit. */
    uint16_t cadence_accel_hz;
    uint16_t cadence_gyro_hz;
    uint16_t cadence_gnss_hz;

    /* --- confirmations et hysteresis — CDC EF-409 ------------------------- */
    uint8_t  confirmations;         /* voies rapides (4 kHz, 1 kHz) */
    uint8_t  confirmations_lentes;  /* voies lentes (GNSS 10 Hz, systeme 1 Hz) */
    uint16_t hysteresis_pmille;     /* seuil de retour = seuil x (1 - h/1000) */

    /* --- impact — CDC EF-401 --------------------------------------------- */
    int32_t  seuil_impact_mg;       /* sur la NORME de la force specifique */

    /* --- decollage — CDC EF-403 ------------------------------------------ */
    int32_t  seuil_decollage_mg;    /* « ‖f‖ proche de zero » */
    uint32_t duree_decollage_us;

    /* --- tonneau et tete-a-queue — CDC EF-402 ---------------------------- */
    int32_t  seuil_lacet_mdegs;     /* debut d'accumulation de l'integrale */
    int32_t  gabarit_lacet_mdeg;    /* integrale au-dela de laquelle on publie */
    int32_t  gabarit_roulis_mdeg;
    int32_t  gabarit_tangage_mdeg;
    uint32_t duree_repos_lacet_us;  /* remise a zero de l'integrale */

    /* --- debut et fin de run — CDC EF-204 -------------------------------- */
    int32_t  seuil_debut_accel_mg;  /* acceleration LONGITUDINALE, pas la norme */
    int32_t  seuil_debut_vitesse_mms;
    int32_t  seuil_fin_vitesse_mms;
    uint32_t duree_fin_us;

    /* --- fix GNSS — CDC EF-405 ------------------------------------------- */
    uint8_t  satellites_min;
    uint8_t  type_fix_min;          /* 3 = 3D, convention UBX */

    /* --- encoche de puissance — CDC EF-612d ------------------------------ */
    uint32_t encoche_moyenne_us;        /* fenetre de moyenne glissante */
    int32_t  encoche_seuil_traction_mg; /* au-dessous, pas de traction a perdre */
    int32_t  encoche_chute_mg;          /* amplitude minimale d'une encoche */
    uint32_t encoche_duree_max_us;      /* au-dela, ce n'est plus « rapide » */
    int32_t  encoche_freinage_mg;       /* deceleration au-dela = freinage, ecarte */

    /* --- defauts systeme — CDC EF-406 ------------------------------------ */
    uint16_t seuil_tension_basse_mv;
    uint8_t  seuil_tampon_pct;
    uint8_t  seuil_sd_pct;
    uint8_t  seuil_autonomie_pct;
    uint8_t  seuil_charge_cpu_pct;
    /* Plancher, en pour mille, de la cadence d'acquisition effective. */
    uint16_t seuil_cadence_pm;
} DetectionsReglages;

/* Valeurs par defaut, tirees de config/vehicule-A.cfg et de robustesse.md.
 * ⚠️ Volontairement LARGES : un seuil trop serre produit des fausses alertes,
 * et une alerte qui crie faux une fois est ignoree pour toujours. Ils se
 * resserreront sur donnees reelles, par le fichier de configuration, sans
 * reflash (CDC EX-13). */
void detections_reglages_defaut(DetectionsReglages *r);

typedef enum {
    DET_REGLAGE_OK              = 0,
    DET_REGLAGE_CADENCE_NULLE   = 1,
    DET_REGLAGE_CONFIRMATIONS   = 2,
    DET_REGLAGE_HYSTERESIS      = 3,
    DET_REGLAGE_SEUIL_ABSURDE   = 4,
    DET_REGLAGE_DUREE_ABSURDE   = 5
} MotifReglageDetection;

/* Refuse un reglage impossible plutot que de le corriger en silence.
 * Exemples reels attrapes ici : une cadence nulle (division par zero dans le
 * calcul du nombre de confirmations), une duree de decollage qui depasserait
 * la capacite du compteur de confirmations, une hysteresis de 100 % (le seuil
 * de retour tomberait a zero, et le detecteur ne se desarmerait jamais). */
bool detections_reglages_verifier(const DetectionsReglages *r,
                                  MotifReglageDetection *motif);

const char *detections_nom_motif_reglage(MotifReglageDetection motif);

/* ===========================================================================
 *  8. ENTREES
 * ========================================================================= */

/* Etat materiel, echantillonne a ~1 Hz — CDC EF-406.
 * Chaque champ porte sa propre validite quand la mesure peut manquer : une
 * autonomie « 0 % » et une autonomie « inconnue » ne se confondent pas. */
typedef struct {
    bool     sd_presente;
    uint8_t  sd_remplissage_pct;
    uint8_t  tampon_remplissage_pct;
    /* ⚠️ Vrai si un run est ouvert, donc si le journal DOIT ecouler le tampon.
       Sans cette information, « tampon sature » se declenche au stand sur un
       anneau de pre-declenchement qui fait exactement son travail — voir la
       cause DET_DEF_TAMPON_SATURE. */
    bool     run_ouvert;
    /* ⚠️ Vrai si une batterie est PHYSIQUEMENT presente (registre d'etat de
       l'AXP2101). Sans elle, l'autonomie n'est pas « inconnue » : elle est
       SANS OBJET — et les deux ne se signalent pas pareil. */
    bool     batterie_presente;
    /* Vrai quand une batterie est PRESENTE mais que sa tension lue est hors de
       toute plage physique : le capteur d'energie repond n'importe quoi. C'est
       un defaut de CAPTEUR, pas une batterie faible — voir principal.cpp. */
    bool     mesure_energie_absurde;
    /* Rapport, en pour mille, entre la cadence d'acquisition EFFECTIVEMENT
       obtenue et celle que le capteur annonce. 1000 = rien ne se perd.
       Vaut 0 tant que la mesure n'a pas eu le temps de s'etablir : la
       condition de defaut doit donc exiger une valeur non nulle, faute de quoi
       elle se declencherait a chaud a chaque demarrage. */
    uint16_t cadence_effective_pm;
    uint8_t  charge_cpu_pct;
    uint16_t tension_mv;
    bool     tension_valide;
    bool     autonomie_valide;      /* etats.h : EstimationEnergie.valide */
    uint8_t  autonomie_pct;
    uint16_t sources_muettes;       /* masque de sources sans reponse — EF-406 */
} EtatMateriel;

/* Point GNSS, ~10 Hz — CDC EF-405, EF-906. */
typedef struct {
    uint64_t horodatage_us;
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;
    int32_t  vitesse_sol_mms;   /* norme horizontale de la vitesse Doppler */
    uint8_t  nb_satellites;
    uint8_t  type_fix;
    uint16_t drapeaux_qualite;  /* sortie de airc_verifier_gnss */
} EchantillonGnssDet;

/* ===========================================================================
 *  9. L'OBJET
 *
 *  Taille fixe, aucun pointeur vers de la memoire allouee (CDC ENF-101).
 * ========================================================================= */
typedef struct {
    DetectionsReglages reglages;
    bool               reglages_valides;
    DetectionsTerrain  terrain;
    EtatSysteme        etat;

    /* --- file d'evenements, circulaire, de taille fixe -------------------- */
    DetectionEvenement file[DET_FILE_EVENEMENTS];
    uint8_t            file_tete;
    uint8_t            file_queue;
    uint8_t            file_nb;
    uint32_t           nb_evenements_perdus;   /* saturant — jamais silencieux */

    /* --- detecteurs a confirmation --------------------------------------- */
    DetecteurSeuil det_impact;
    DetecteurSeuil det_decollage;
    DetecteurSeuil det_ecretage;
    DetecteurSeuil det_debut_vitesse;
    DetecteurSeuil det_fin_vitesse;
    DetecteurSeuil det_fix;
    DetecteurSeuil det_defaut[DET_NB_DEFAUTS];

    /* --- voie acceleration ------------------------------------------------ */
    bool     accel_amorce;
    uint64_t t_accel_precedent_us;
    /* ⚠️ Cretes et minima sont conserves AU CARRE : la racine n'est calculee
     * qu'a la publication d'un evenement, jamais dans le chemin a 4 kHz. */
    int64_t  norme_crete_mg2;
    uint64_t t_debut_decollage_us;
    int64_t  norme_min_decollage_mg2;
    bool     en_vol;
    int32_t  accel_long_mg;          /* dernier echantillon longitudinal */

    /* --- voie gyroscope : integrale de lacet — CDC EF-402 ---------------- */
    bool     gyro_amorce;
    uint64_t t_gyro_precedent_us;
    int64_t  integrale_lacet_mdeg_us;/* accumulateur haute resolution */
    uint64_t t_derniere_rotation_us;
    bool     tonneau_publie;         /* un seul evenement par episode */

    /* --- attitude embarquee, optionnelle --------------------------------- */
    bool     attitude_valide;
    int32_t  roulis_mdeg;
    int32_t  tangage_mdeg;

    /* --- encoche de puissance — CDC EF-612d ------------------------------ */
    uint16_t encoche_n_moyenne;      /* echantillons par fenetre, calcule a l'init */
    uint16_t encoche_compteur;
    int32_t  encoche_somme_mg;
    uint64_t encoche_t_debut_fenetre_us;
    bool     encoche_sommet_valide;
    int32_t  encoche_sommet_mg;
    uint64_t encoche_t_sommet_us;
    int32_t  encoche_min_mg;
    uint64_t encoche_t_min_us;
    uint8_t  encoche_confirmations;
    uint32_t nb_encoches_ecartees_freinage;  /* diagnostic, journalise */

    /* --- voie GNSS -------------------------------------------------------- */
    bool     gnss_amorce;
    uint64_t t_gnss_precedent_us;
    int32_t  distance_depart_precedente_mm;
    int32_t  distance_arrivee_precedente_mm;
    int32_t  abscisse_depart_precedente_mm;
    int32_t  abscisse_arrivee_precedente_mm;
    bool     distances_precedentes_valides;
    int32_t  vitesse_sol_mms;
    uint64_t t_debut_arret_us;
    bool     arret_amorce;

    /* --- run -------------------------------------------------------------- */
    bool     run_en_cours;
    uint64_t t_candidat_debut_run_us;   /* premier echantillon au-dessus du seuil */

    /* --- diagnostic — CDC EF-410, ENF-306 --------------------------------- */
    uint32_t nb_dt_aberrants;        /* horodatages incoherents, comptes et dits */
    uint32_t nb_evenements_emis;
} Detections;

/* ---------------------------------------------------------------------------
 *  Cycle de vie
 * ------------------------------------------------------------------------- */

/* Initialise. Rend false si les reglages sont refuses : dans ce cas AUCUNE
 * detection n'est active et `detections_actives` rend false — un module qui
 * detecterait « a peu pres » sur des reglages faux serait pire qu'un module
 * eteint (CDC ENF-306). */
bool detections_init(Detections *d, const DetectionsReglages *reglages,
                     MotifReglageDetection *motif);

/* Vrai si le module a des reglages valides et detecte reellement. */
bool detections_actives(const Detections *d);

/* Charge ou oublie le terrain declare. Sans terrain, les detections de debut
 * et de fin de run reposent sur les seuls seuils dynamiques — ce qui est
 * annonce par `seuil` dans l'evenement, jamais tu. */
void detections_terrain_charger(Detections *d, const DetectionsTerrain *terrain);
void detections_terrain_oublier(Detections *d);

/* L'etat systeme courant, qui INHIBE structurellement certaines detections.
 * Exemple : pas de detection d'impact au stand — la voiture qu'on pose sur
 * l'etabli depasse 12 g (CDC EF-703, features.md 7.2). */
void detections_definir_etat(Detections *d, EtatSysteme etat);

/* ---------------------------------------------------------------------------
 *  Alimentation — contexte ① uniquement
 *
 *  Les valeurs sont en UNITES PHYSIQUES ENTIERES, dans le repere CORPS
 *  Z-BAS (x avant, y droite, z vers le bas), force specifique.
 *
 *  ⚠️ Au repos et a plat, la force specifique vaut (0, 0, -1000) mg, PAS
 *  (0, 0, +1000). La conversion depuis la convention Z-HAUT des fiches MEMS
 *  est la responsabilite du pilote de capteur, comme pour l'estimateur
 *  (airc_estimateur.h). Ce module ne la refait pas et ne la devine pas.
 *
 *  Les valeurs BRUTES, elles, continuent vers le log sans passer par ici
 *  (CDC EF-108, ENF-301).
 * ------------------------------------------------------------------------- */
void detections_maj_accel(Detections *d, uint64_t horodatage_us,
                          int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
                          uint16_t drapeaux_qualite);

void detections_maj_gyro(Detections *d, uint64_t horodatage_us,
                         int32_t gx_mdegs, int32_t gy_mdegs, int32_t gz_mdegs,
                         uint16_t drapeaux_qualite);

/* Attitude issue de l'estimateur embarque. `valide` vient de l'estimateur
 * (airc_est_sain + incertitude par axe). Tant qu'elle est fausse, la detection
 * de tonneau repose sur le SEUL critere gyroscopique, et l'evenement publie
 * DET_VALEUR_INDISPONIBLE en roulis — jamais un zero trompeur. */
void detections_maj_attitude(Detections *d, uint64_t horodatage_us, bool valide,
                             int32_t roulis_mdeg, int32_t tangage_mdeg);

void detections_maj_gnss(Detections *d, const EchantillonGnssDet *g);

void detections_maj_systeme(Detections *d, uint64_t horodatage_us,
                            const EtatMateriel *m);

/* ---------------------------------------------------------------------------
 *  Vidange de la file
 *
 *  Rend false quand la file est vide. A appeler jusqu'a false a chaque tour de
 *  boucle du contexte ①.
 * ------------------------------------------------------------------------- */
bool detections_evenement_suivant(Detections *d, DetectionEvenement *sortie);

/* Nombre d'evenements PERDUS faute de place dans la file. Doit etre journalise
 * : une detection qui disparait sans trace est exactement ce que ENF-306
 * interdit. */
uint32_t detections_evenements_perdus(const Detections *d);

#endif /* AIRC_DETECTIONS_H */
