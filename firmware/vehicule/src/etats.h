/* ===========================================================================
 *  AI_RC — machine a etats et gestion d'energie du vehicule
 *
 *  CDC rev. G : EF-250 a EF-259, EF-209, EF-904, ENF-306, ENF-308, ENF-404,
 *               EX-11, EX-13.
 *
 *  ---------------------------------------------------------------------------
 *  CE QUE CE MODULE EST, ET CE QU'IL N'EST PAS
 *
 *  Il DECIDE : quel etat, quelle politique d'energie, quand annoncer, quand
 *  refuser d'armer, quelle autonomie restante — et avec quelle validite.
 *
 *  Il N'AGIT PAS : il n'appelle ni esp_light_sleep_start(), ni le pilote GNSS,
 *  ni la radio, ni l'ecran. Il rend une POLITIQUE ; l'application l'applique.
 *
 *  Consequence voulue : ce fichier ne depend d'aucun materiel, se compile sur
 *  un PC et se teste entierement sans carte (CDC §6.1). Une machine a etats qui
 *  ne peut se verifier que sur la piste ne se verifie jamais.
 *
 *  ---------------------------------------------------------------------------
 *  LES DEUX PIEGES QUE CE MODULE EXISTE POUR EVITER
 *
 *  1. CDC EF-254 — AUCUNE economie d'energie en etat ARME.
 *     Un GNSS en economie ou une centrale a cadence reduite au moment de
 *     l'armement compromet le pre-declenchement : le lancement est manque, or
 *     c'est precisement ce qu'on veut analyser. Cette regle n'est pas confiee a
 *     la vigilance du relecteur : elle est VERIFIEE A LA COMPILATION par
 *     `static_assert` sur la table des politiques (voir etats.cpp).
 *
 *  2. CDC EF-255 — le vehicule ANNONCE son endormissement AVANT de dormir.
 *     Sans cette annonce, la station sol crie « silence radio » a chaque arret
 *     de la voiture. Une alerte qui crie faux une fois est ignoree pour
 *     toujours. L'endormissement est donc en DEUX TEMPS : la machine demande
 *     l'annonce, l'application confirme son emission, et seulement ensuite le
 *     sommeil est autorise.
 *
 *  ---------------------------------------------------------------------------
 *  DISCIPLINE (CDC ENF-101, ENF-106, stack.md §4)
 *    C++17 restreint : ni exception, ni RTTI, ni allocation, ni conteneur STL.
 *    Aucun flottant : le temps est en uint64_t microsecondes, l'energie en
 *    entiers. Un flottant pour le temps perd la milliseconde au bout de 4 h.
 *  ========================================================================= */

#ifndef AIRC_ETATS_H
#define AIRC_ETATS_H

#include <stdint.h>
#include <stdbool.h>

/* ===========================================================================
 *  0. ⚠️ PHASE A — ETAT_SOMMEIL EST RETIRE DU DOMAINE ATTEIGNABLE
 *
 *  Ce qui a ete constate (phase-0.md §3.1 D4) : l'etat SOMMEIL n'avait AUCUNE
 *  sortie logicielle, et le sommeil profond n'etait arme NULLE PART. Le
 *  vehicule restait donc allume, bloque et injoignable — consommant comme s'il
 *  etait eveille, repondant comme s'il etait mort — et la station sol ne levait
 *  aucune alerte, parce que l'endormissement avait ete correctement annonce
 *  (EF-255). C'est le pire etat possible.
 *
 *  Deux issues etaient recevables : armer le vrai sommeil profond, ou retirer
 *  l'etat. LE VRAI SOMMEIL N'EST PAS ARMABLE AUJOURD'HUI, pour trois raisons
 *  verifiees, et aucune n'est une question de logiciel :
 *
 *    1. le pilote QMI8658 n'expose aucun reveil sur mouvement (qmi8658.h : ni
 *       registre WoM, ni seuil, ni commande) ;
 *    2. aucune broche d'interruption du capteur inertiel n'existe dans sa
 *       configuration (`Qmi8658Config` ne porte que `broche_cs`), et le
 *       brochage de la T-Beam Supreme n'est pas verifie carte en main
 *       (materiel-verifie.md §2, phase-0.md §2 « prealable materiel ») ;
 *    3. `esp_sleep_enable_ext0/ext1_wakeup` exige une broche RTC valide. Armer
 *       `esp_deep_sleep_start` sur une source de reveil non verifiee rend la
 *       carte muette jusqu'a une coupure physique — soit exactement le defaut
 *       qu'on corrige, en pire, parce qu'il serait alors irreversible en piste.
 *
 *  DONC, dans cette version : la VEILLE est l'etat d'economie le plus profond
 *  atteignable, et le vehicule reste JOIGNABLE en permanence. Rien n'est perdu
 *  en consommation : le firmware n'appliquait de toute facon aucune economie
 *  supplementaire en SOMMEIL (phase-0.md §3.2 D10), donc les deux etats
 *  consommaient a l'identique. On perd un etat qui mentait, pas des milliampere-
 *  heures.
 *
 *  ⚠️ La valeur numerique 3 reste RESERVEE et n'est pas reattribuee : elle part
 *  dans le log et dans les trames (CDC EX-02, voir §1 ci-dessous). Les
 *  decodeurs du sol et du PC continuent de la connaitre.
 *
 *  POUR REINTRODUIRE L'ETAT — les trois conditions, dans cet ordre :
 *    a) ajouter au pilote QMI8658 la configuration du reveil sur mouvement
 *       (seuil, duree, routage sur INT1 ou INT2) ;
 *    b) relever et VERIFIER carte en main la broche d'interruption, et la
 *       rendre configurable comme `broche_cs` ;
 *    c) armer `esp_sleep_enable_ext0_wakeup` puis `esp_deep_sleep_start` dans
 *       `appliquer_politique`, EN VERIFIANT LE CODE DE RETOUR : on ne s'endort
 *       que si la source de reveil a ete acceptee, jamais « pour voir ».
 *  Ensuite seulement, passer cette macro a 1. Le chemin de retour existe deja
 *  et n'a pas ete touche (`etats_init_reveil_sommeil`, et la lecture de
 *  `esp_sleep_get_wakeup_cause` dans principal.cpp).
 * ========================================================================= */
#define AIRC_ETATS_SOMMEIL_ATTEIGNABLE  0

/* ===========================================================================
 *  1. LES ETATS
 *
 *  ⚠️ Ces valeurs numeriques partent dans le log : `AircSys.etat` et
 *  `AircBattement.etat_systeme` (airc_trames.h). Elles font donc partie du
 *  FORMAT : on peut en ajouter a la fin, jamais en renumeroter une (CDC EX-02).
 * ========================================================================= */
typedef enum {
    ETAT_BOOT            = 0,  /* auto-test en cours ou echoue */
    ETAT_STAND           = 1,  /* stand actif : config, vidange, calibration */
    ETAT_VEILLE          = 2,  /* FIX GNSS CONSERVE — EF-251, EF-252.
                                * ⚠️ Etat d'economie le PLUS PROFOND atteignable
                                * dans cette version (voir §0). */
    ETAT_SOMMEIL         = 3,  /* EF-253 — ⚠️ NON ATTEIGNABLE (voir §0).
                                * Valeur RESERVEE au format (EX-02) : jamais
                                * reattribuee, jamais emise par cette version.
                                * Toute machine qui s'y trouverait en sort en
                                * temps borne (etats_maj, etats_signaler_activite). */
    ETAT_ARME            = 4,  /* pleine cadence, JAMAIS d'economie — EF-254 */
    ETAT_RUN             = 5,
    ETAT_REFROIDISSEMENT = 6,  /* EF-211 : le pic thermique arrive apres */
    ETAT_NB              = 7
} EtatSysteme;

const char *etats_nom(EtatSysteme etat);

/* Motif d'une transition — journalise avec l'evenement AIRC_EVT_CHANGE_ETAT.
 * Un changement d'etat sans motif ne serait pas rejugeable apres coup. */
typedef enum {
    MOTIF_INITIALISATION        = 0,
    MOTIF_AUTOTEST_OK           = 1,
    MOTIF_AUTOTEST_ECHOUE       = 2,
    MOTIF_INACTIVITE            = 3,  /* > veille_apres_us */
    MOTIF_INACTIVITE_LONGUE     = 4,  /* > sommeil_apres_us */
    MOTIF_ACTIVITE              = 5,  /* mouvement ou commande */
    MOTIF_ARMEMENT              = 6,
    MOTIF_DESARMEMENT           = 7,
    MOTIF_DEBUT_RUN             = 8,
    MOTIF_FIN_RUN               = 9,
    MOTIF_REFROIDISSEMENT_FINI  = 10,
    MOTIF_REVEIL_SOMMEIL        = 11,
    MOTIF_ENERGIE_CRITIQUE      = 12  /* ENF-308 : vidange d'urgence */
} MotifTransition;

const char *etats_nom_motif(MotifTransition motif);

typedef struct {
    uint64_t        horodatage_us;
    EtatSysteme     depuis;
    EtatSysteme     vers;
    MotifTransition motif;
} EtatsTransition;

/* ===========================================================================
 *  2. LA POLITIQUE D'ENERGIE
 *
 *  Une politique par etat, dans une TABLE CONSTANTE. Deux raisons :
 *
 *    - elle se relit d'un coup d'oeil, ce qu'un `switch` disperse ne permet
 *      pas ;
 *    - elle se VERIFIE A LA COMPILATION. EF-254, EF-258 et ENF-404 sont des
 *      proprietes de cette table, et etats.cpp les impose par `static_assert`.
 *
 *  Les cadences sont exprimees en CLASSES, pas en hertz : les hertz sont de la
 *  configuration (CDC EF-101c, EX-11) et n'ont rien a faire dans une table
 *  figee. `etats_cadence_*` resout une classe en hertz avec les reglages.
 * ========================================================================= */

typedef enum {
    CADENCE_ARRET             = 0,  /* capteur au repos complet */
    CADENCE_REVEIL_MOUVEMENT  = 1,  /* seule l'interruption de mouvement vit */
    CADENCE_REDUITE           = 2,  /* pre-declenchement grossier */
    CADENCE_PLEINE            = 3   /* cadence configuree, sans concession */
} ClasseCadence;

typedef enum {
    GNSS_ARRET     = 0,
    GNSS_BACKUP    = 1,  /* alimentation de sauvegarde : fix PERDU, 1 a 5 s au reveil */
    GNSS_ECONOMIE  = 2,  /* power-save : fix CONSERVE — EF-252 */
    GNSS_PLEIN     = 3
} ModeGnssEtat;

typedef enum {
    RADIO_ARRET   = 0,
    RADIO_BALISE  = 1,  /* EF-302c : une trame toutes les 5 s */
    RADIO_ECOUTE  = 2,
    RADIO_RUN     = 3   /* mode configure : classique, max ou balise */
} ModeRadioEtat;

typedef struct {
    uint8_t classe_cadence_imu;   /* ClasseCadence */
    uint8_t mode_gnss;            /* ModeGnssEtat */
    uint8_t mode_radio;           /* ModeRadioEtat */
    bool    oled_allume;          /* EF-258 : eteint hors STAND */
    bool    wifi_bt_autorises;    /* ENF-404, EF-209 : STAND uniquement */
    bool    log_actif;
    bool    veille_legere_autorisee;  /* light sleep */
    bool    veille_profonde_autorisee;/* deep sleep */
} PolitiqueEnergie;

/* Politique de l'etat demande. Jamais NULL : un etat hors domaine rend la
 * politique de BOOT, qui n'autorise rien. */
const PolitiqueEnergie *etats_politique(EtatSysteme etat);

/* ===========================================================================
 *  3. REGLAGES — tout est configurable (CDC EX-11, EX-13)
 * ========================================================================= */

/* Points de la courbe tension a vide -> etat de charge.
 * 11 points : 0, 10, ... 100 %. Une courbe, pas une formule : la relation
 * n'est pas affine et une affine se tromperait de 20 points en fin de charge. */
#define ETATS_OCV_NB_POINTS 11u

typedef struct {
    /* --- temporisations — CDC EF-251, EF-253, EF-211 --- */
    uint64_t veille_apres_us;
    /* ⚠️ INERTE tant que `AIRC_ETATS_SOMMEIL_ATTEIGNABLE` vaut 0 (voir §0) :
     * plus aucune transition ne s'appuie dessus. Le reglage reste LU, VERIFIE
     * et conserve — le format de `vehicule-A.cfg` ne change pas, et le jour ou
     * le sommeil est arme il reprend son role sans rien resaisir. Le firmware
     * l'ANNONCE au demarrage plutot que de l'ignorer en silence (ENF-306). */
    uint64_t sommeil_apres_us;
    uint64_t refroidissement_us;

    /* --- annonce d'endormissement — CDC EF-255 --- */
    uint64_t annonce_timeout_us;   /* au-dela, on dort quand meme, EN LE DISANT */

    /* --- cadences resolues depuis les classes — CDC EF-101c --- */
    uint16_t cadence_imu_pleine_hz;
    uint16_t cadence_imu_reduite_hz;
    uint16_t cadence_gnss_pleine_hz;
    uint16_t cadence_gnss_economie_hz;

    /* --- ecran — CDC EF-258 ---
     * ⚠️ Ce reglage ne peut qu'ETEINDRE. Il ne peut pas allumer l'OLED hors
     * STAND : la table des politiques l'interdit, et `etats_reglages_verifier`
     * refuse une configuration qui le demanderait, au lieu de l'ignorer en
     * silence (CDC ENF-306). */
    bool     oled_eteint_au_stand;

    /* --- energie — CDC EF-256, EF-257, ENF-308 --- */
    uint32_t capacite_batterie_mah;
    uint16_t fraction_exploitable_pmille; /* tension de coupure + rendement + froid */
    uint16_t tension_ocv_mv[ETATS_OCV_NB_POINTS]; /* croissante, 0 -> 100 % */
    uint16_t courant_repos_max_ma;   /* au-dela, l'OCV est fausse par la charge */
    uint16_t resistance_interne_mohm;/* 0 = inconnue : pas de correction possible */
    uint16_t tension_critique_mv;    /* ENF-308 : vidange d'urgence du tampon */
    uint8_t  seuil_autonomie_pct;    /* EF-257 : alerte CAUTION en dessous */
} EtatsReglages;

/* Reglages par defaut, cales sur config/vehicule-A.cfg et baseline.md §1.1.
 * ⚠️ Les valeurs d'energie sont des ORDRES DE GRANDEUR de fiche technique. La
 * carte mesure sa propre consommation (EF-256) : apres une seule session, elles
 * sont remplacees par des mesures. */
void etats_reglages_defaut(EtatsReglages *r);

typedef enum {
    REGLAGE_OK                    = 0,
    REGLAGE_TEMPORISATIONS        = 1,  /* veille >= sommeil, ou nulle */
    REGLAGE_CADENCE_NULLE         = 2,
    REGLAGE_CAPACITE_NULLE        = 3,
    REGLAGE_OCV_NON_CROISSANTE    = 4,
    REGLAGE_FRACTION_ABSURDE      = 5,
    REGLAGE_SEUIL_AUTONOMIE       = 6
} MotifReglageInvalide;

/* Verifie les reglages AVANT de s'en servir. Rend false et renseigne `motif`.
 * ⚠️ Un reglage absurde n'est pas corrige en silence : il est REFUSE et
 * annonce (CDC ENF-306). Une cadence a zero, par exemple, produirait une
 * division par zero ou une temporisation infinie — donc un vehicule qui ne
 * s'endort jamais, ou qui s'endort en plein run. */
bool etats_reglages_verifier(const EtatsReglages *r, MotifReglageInvalide *motif);

const char *etats_nom_motif_reglage(MotifReglageInvalide motif);

/* ===========================================================================
 *  4. ESTIMATION D'ENERGIE — CDC EF-256, EF-257
 *
 *  ⚠️ LA REGLE QUI GOUVERNE CETTE PARTIE :
 *     jamais un nombre plausible quand l'entree ne le permet pas.
 *
 *  L'autonomie restante suppose de connaitre l'etat de charge INITIAL. Il se
 *  lit sur la tension a vide — donc uniquement si la carte est au repos au
 *  demarrage. Si elle demarre en charge, ou moteur branche, l'OCV est fausse
 *  par la chute ohmique et l'etat de charge initial est INCONNU.
 *
 *  Dans ce cas ce module ne publie AUCUN pourcentage : il publie
 *  `valide = false` et le motif. Un « 78 % » invente serait exactement le
 *  defaut que ce projet refuse — il ne fait pas planter, il fait decider sur
 *  du faux.
 * ========================================================================= */

typedef enum {
    ENERGIE_VALIDE              = 0,
    ENERGIE_SOURCE_ABSENTE      = 1,  /* AXP2101 muet */
    ENERGIE_SOC_INITIAL_INCONNU = 2,  /* demarrage sous charge, OCV inexploitable */
    ENERGIE_EN_CHARGE           = 3,  /* courant negatif : pas d'autonomie a annoncer */
    ENERGIE_CONSOMMATION_NULLE  = 4,  /* courant moyen ~0 : division impossible */
    ENERGIE_CAPACITE_INCONNUE   = 5
} MotifEnergie;

typedef struct {
    bool     valide;                 /* false => les champs estimes n'ont PAS de sens */
    uint8_t  motif;                  /* MotifEnergie */
    uint16_t tension_mv;             /* mesure brute, toujours renseignee si mesuree */
    int16_t  courant_ma;             /* signe : negatif = charge */
    uint8_t  charge_restante_pct;    /* valide seulement si `valide` */
    uint32_t autonomie_restante_s;   /* valide seulement si `valide` */
    uint32_t charge_consommee_mah;   /* comptage coulometrique depuis le demarrage */
    bool     tension_critique;       /* ENF-308 — independant de `valide` :
                                        une sous-tension se mesure directement */
    bool     sous_seuil_autonomie;   /* EF-257 — faux tant que `valide` est faux */
} EstimationEnergie;

const char *etats_nom_motif_energie(MotifEnergie motif);

/* Meme motif, en 13 caracteres au maximum : l'ecran de bord n'a pas la place
 * des phrases. Voir le commentaire d'implementation dans etats.cpp. */
const char *etats_code_motif_energie(MotifEnergie motif);

/* ===========================================================================
 *  5. ARMEMENT — CDC EF-904, EF-406
 *
 *  « Le systeme DOIT refuser d'armer si aucun terrain n'est charge, ou si la
 *    position courante est hors du terrain declare. »
 *  Un run enregistre sur le mauvais terrain est un run perdu a l'analyse.
 * ========================================================================= */

typedef struct {
    bool     autotest_ok;
    bool     terrain_charge;              /* EF-904 */
    bool     position_dans_terrain;       /* EF-904 */
    bool     config_crc_valide;           /* ENF-307 */
    bool     parametres_vehicule_complets;/* masse, Ø pneu, rapport final != 0 — EX-11 */
    bool     sources_obligatoires_presentes; /* airc_registre_obligatoires_presentes */
    bool     fix_gnss_suffisant;          /* EF-105 */
    bool     stockage_pret;               /* SD montee ou tampon PSRAM pret */
} ConditionsArmement;

typedef enum {
    REFUS_AUCUN                  = 0,
    REFUS_ETAT_INCOMPATIBLE      = 1,  /* on n'arme que depuis STAND, VEILLE ou
                                          SOMMEIL — jamais depuis BOOT, ARME,
                                          RUN ou REFROIDISSEMENT */
    REFUS_REGLAGES_INVALIDES     = 2,
    REFUS_AUTOTEST               = 3,
    REFUS_TERRAIN_ABSENT         = 4,
    REFUS_HORS_TERRAIN           = 5,
    REFUS_CONFIG_INVALIDE        = 6,
    REFUS_PARAMETRES_INCOMPLETS  = 7,
    REFUS_SOURCES_ABSENTES       = 8,
    REFUS_FIX_INSUFFISANT        = 9,
    REFUS_STOCKAGE               = 10,
    REFUS_ENERGIE_CRITIQUE       = 11
} MotifRefusArmement;

const char *etats_nom_refus(MotifRefusArmement motif);

/* ===========================================================================
 *  6. L'OBJET
 *
 *  Taille fixe, aucun pointeur vers de la memoire allouee (CDC ENF-101).
 *  Les champs sont exposes pour le test et le diagnostic ; ils se lisent, ils
 *  ne s'ecrivent pas depuis l'exterieur.
 * ========================================================================= */
typedef struct {
    EtatsReglages reglages;
    bool          reglages_valides;

    EtatSysteme   etat;
    uint64_t      t_entree_etat_us;
    uint64_t      t_derniere_activite_us;
    uint64_t      t_maintenant_us;

    bool          autotest_ok;
    bool          fix_a_reconstruire;   /* vrai apres un reveil de SOMMEIL */

    /* --- annonce d'endormissement en deux temps — CDC EF-255 --- */
    bool          annonce_en_attente;
    bool          annonce_confirmee;
    EtatSysteme   annonce_cible;
    uint64_t      t_demande_annonce_us;
    uint32_t      nb_annonces_non_confirmees; /* compteur saturant, journalise */

    /* --- energie --- */
    EstimationEnergie energie;
    /* Vrai si VBUS alimente la carte — voir etats_signaler_alimentation_externe. */
    bool              alimentation_externe;
    bool          soc_initial_connu;
    uint32_t      soc_initial_pmille;
    int64_t       charge_consommee_ma_us;   /* comptage coulometrique */
    int32_t       courant_moyen_ma_x256;    /* moyenne glissante entiere */
    bool          courant_moyen_amorce;
    bool          mesure_energie_amorcee;
    uint64_t      t_derniere_mesure_energie_us;
    uint32_t      nb_trous_comptage;        /* intervalles non integres, saturant */

    /* --- diagnostic --- */
    uint32_t      nb_transitions;
    uint32_t      nb_refus_armement;
    MotifRefusArmement dernier_refus;
} Etats;

/* ---------------------------------------------------------------------------
 *  Cycle de vie
 * ------------------------------------------------------------------------- */

/* Initialise en ETAT_BOOT. Rend false si les reglages sont refuses : dans ce
 * cas la machine reste en BOOT, n'arme jamais, et `motif` dit pourquoi.
 * ⚠️ Un demarrage sur des reglages invalides n'est PAS un demarrage degrade
 * silencieux : il est bloquant et annonce. */
bool etats_init(Etats *e, const EtatsReglages *reglages, uint64_t maintenant_us,
                MotifReglageInvalide *motif);

/* Variante de demarrage apres un reveil de SOMMEIL.
 * ⚠️ Le deep sleep de l'ESP32-S3 REDEMARRE le processeur : au reveil, le code
 * repasse par le demarrage. L'application doit appeler ceci a la place de
 * `etats_init` quand la cause de reveil est l'interruption de mouvement du
 * capteur inertiel. La machine repart en STAND avec `fix_a_reconstruire`,
 * parce que le GNSS etait en sauvegarde : son fix est perdu pour 1 a 5 s
 * (baseline.md §1.3). Le dire est indispensable — le taire ferait croire a une
 * position valide. */
bool etats_init_reveil_sommeil(Etats *e, const EtatsReglages *reglages,
                               uint64_t maintenant_us, MotifReglageInvalide *motif);

/* Resultat de l'auto-test de demarrage. BOOT -> STAND si `ok`. */
void etats_autotest_termine(Etats *e, bool ok, uint64_t maintenant_us);

/* ---------------------------------------------------------------------------
 *  Entretien periodique
 *
 *  A appeler regulierement (typiquement 10 Hz depuis le coeur 0). Rend true si
 *  une transition a eu lieu, et la decrit dans `transition` — que l'appelant
 *  journalise en AIRC_EVT_CHANGE_ETAT.
 *
 *  ⚠️ Cette fonction ne dort jamais, n'attend jamais et ne bloque jamais.
 * ------------------------------------------------------------------------- */
bool etats_maj(Etats *e, uint64_t maintenant_us, EtatsTransition *transition);

/* ---------------------------------------------------------------------------
 *  Stimuli
 * ------------------------------------------------------------------------- */
typedef enum {
    ACTIVITE_MOUVEMENT       = 0,  /* detecte par la centrale inertielle */
    ACTIVITE_COMMANDE_SOL    = 1,  /* voie montante — EF-308 */
    ACTIVITE_COMMANDE_LOCALE = 2,  /* bouton — IF-07 */
    ACTIVITE_LIAISON_PC      = 3   /* WiFi au stand — IF-03 */
} SourceActivite;

/* Reveille depuis VEILLE — ET depuis SOMMEIL — et rearme la temporisation
 * d'inactivite.
 * ⚠️ SOMMEIL n'est plus atteignable (§0), mais cette sortie existe quand meme :
 * une machine a etats dont un etat n'a pas de sortie est un piege qui attend son
 * heure. Si le sommeil profond est un jour arme, son reveil materiel passera
 * toujours par `etats_init_reveil_sommeil` (la puce redemarre) ; ce chemin-ci
 * est la garantie logicielle, pas le chemin nominal. */
void etats_signaler_activite(Etats *e, uint64_t maintenant_us, SourceActivite source);

/* Armement explicite (bouton ou station sol). Rend false et renseigne `motif`
 * si une condition manque — jamais d'armement « pour voir ». */
bool etats_armer(Etats *e, uint64_t maintenant_us, const ConditionsArmement *c,
                 MotifRefusArmement *motif);

bool etats_desarmer(Etats *e, uint64_t maintenant_us);

/* Debut et fin de run, tels que detections.cpp les a dates.
 * Le debut n'est accepte que depuis ARME : c'est ce qui garantit qu'un run ne
 * demarre jamais au stand, et que le pre-declenchement tournait deja. */
bool etats_debut_run(Etats *e, uint64_t horodatage_us);
bool etats_fin_run(Etats *e, uint64_t horodatage_us);

/* ---------------------------------------------------------------------------
 *  Endormissement en deux temps — CDC EF-255
 *
 *  Sequence imposee :
 *      1. `etats_maj` decide l'endormissement -> `annonce_en_attente` = true
 *      2. l'application emet AIRC_EVT_ENDORMISSEMENT (trame prioritaire)
 *      3. l'application appelle `etats_annonce_emise`
 *      4. `etats_maj` effectue alors la transition et la politique autorise le
 *         sommeil
 *
 *  Si l'etape 3 n'arrive pas avant `annonce_timeout_us`, la transition se fait
 *  quand meme — le vehicule ne peut pas rester eveille indefiniment parce que
 *  la radio est muette — mais `nb_annonces_non_confirmees` est incremente et
 *  journalise. Le mode degrade est explicite, pas subi (CDC ENF-306).
 * ------------------------------------------------------------------------- */
bool etats_annonce_en_attente(const Etats *e, EtatSysteme *cible);
void etats_annonce_emise(Etats *e, uint64_t maintenant_us);

/* ---------------------------------------------------------------------------
 *  Energie — CDC EF-256, EF-257, ENF-308
 *
 *  `mesure_valide` vient du pilote AXP2101 : false si le composant n'a pas
 *  repondu. Dans ce cas l'estimation devient invalide avec le motif
 *  ENERGIE_SOURCE_ABSENTE — et surtout pas figee sur sa derniere valeur, qui
 *  vieillirait en silence.
 * ------------------------------------------------------------------------- */
void etats_maj_energie(Etats *e, uint64_t maintenant_us, bool mesure_valide,
                       uint16_t tension_mv, int16_t courant_ma);

const EstimationEnergie *etats_energie(const Etats *e);

/* ---------------------------------------------------------------------------
 *  ALIMENTATION EXTERNE — CDC EF-251, precision du 1er septembre 2026
 *
 *  ⚠️ POURQUOI CE SIGNAL EXISTE. EF-251 fait passer STAND en VEILLE apres une
 *  periode d'immobilite, et EF-258 y coupe l'ecran. C'est juste SUR BATTERIE :
 *  la veille est une economie d'energie. Branche en USB au stand, elle
 *  n'economise rien — elle eteint l'ecran au bout de deux minutes pendant
 *  qu'on travaille dessus, ce qui se lit comme une panne et non comme une
 *  politique. L'operateur l'a signale comme un defaut, et il avait raison de
 *  le lire ainsi : rien ne l'annoncait.
 *
 *  La regle ajoutee est donc etroite et defendable : PAS DE MISE EN VEILLE PAR
 *  TEMPORISATION TANT QU'UNE SOURCE EXTERNE ALIMENTE LA CARTE. Tout le reste
 *  est inchange — les transitions par activite, par armement, par energie
 *  critique ne sont pas touchees.
 *
 *  Defaut : `false`. Une carte qui ne sait pas se met en veille, comme avant.
 * ------------------------------------------------------------------------- */
void etats_signaler_alimentation_externe(Etats *e, bool presente);

/* ---------------------------------------------------------------------------
 *  Lectures
 * ------------------------------------------------------------------------- */
EtatSysteme etats_courant(const Etats *e);

/* Cadence a appliquer a la centrale inertielle dans l'etat courant, en hertz.
 * 0 signifie « capteur en attente de mouvement », pas « cadence inconnue ». */
uint16_t etats_cadence_imu_hz(const Etats *e);

/* Cadence GNSS dans l'etat courant, en hertz. 0 = module en sauvegarde ou
 * eteint : le fix est PERDU, et l'appelant doit le traiter comme tel. */
uint16_t etats_cadence_gnss_hz(const Etats *e);

/* Vrai si le sommeil (leger ou profond) est autorise MAINTENANT : etat le
 * permettant ET aucune annonce en attente. C'est la seule porte que
 * l'application doit consulter avant d'endormir quoi que ce soit. */
bool etats_sommeil_autorise(const Etats *e);

/* Vrai si l'OLED doit etre allume. Combine la table des politiques (EF-258)
 * et le reglage `oled_eteint_au_stand`, qui ne peut qu'eteindre davantage. */
bool etats_oled_allume(const Etats *e);

/* Vrai si le WiFi et le Bluetooth sont autorises dans l'etat courant.
 * ⚠️ CDC ENF-404 : ils partagent le 2,4 GHz avec la liaison de commande AFHDS3
 * du pilote. Hors STAND, la reponse est toujours false. */
bool etats_wifi_bt_autorises(const Etats *e);

#endif /* AIRC_ETATS_H */
