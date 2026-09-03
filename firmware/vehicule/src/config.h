/* ===========================================================================
 *  AI_RC — lecture du profil vehicule et du terrain
 *
 *  CDC : IF-04 (configuration vehicule) · IF-04b (configuration terrain)
 *        ENF-307 (fichier protege par CRC, repli documente sur les defauts)
 *        ENF-101 (aucune allocation dynamique) · EX-11 · EX-13
 *        EF-901 a EF-905 (le terrain est un objet de configuration)
 *
 *  ---------------------------------------------------------------------------
 *  CE QUE CE MODULE GARANTIT, ET POURQUOI IL EST ECRIT COMME CA
 *  ---------------------------------------------------------------------------
 *
 *  1. AUCUNE ALLOCATION. L'analyse se fait avec un tampon de ligne de taille
 *     fixe, sur un flux d'octets. C'est precisement pour cela que le format a
 *     ete choisi pauvre (pas de tableau, pas d'imbrication, pas de chaine
 *     multiligne) : un sous-ensemble de TOML analysable en un seul passage.
 *
 *  2. RIEN N'EST IGNORE EN SILENCE. Une cle inconnue, une section inconnue,
 *     une cle en double, une valeur hors bornes, une ligne trop longue : tout
 *     est compte, nomme, et remonte a l'appelant. Une faute de frappe dans un
 *     seuil ne doit JAMAIS se traduire par un defaut applique dans le dos de
 *     l'operateur — c'est exactement la classe de defaut que le CDC appelle
 *     « une valeur fausse presentee comme juste ».
 *
 *  3. LE REPLI EST ANNONCE (ENF-306, ENF-307). Fichier illisible ou CRC faux
 *     => la structure est remise aux valeurs par defaut, `repli_defauts` est
 *     vrai, et l'armement est refuse. Jamais un melange silencieux entre des
 *     valeurs lues et des valeurs supposees.
 *
 *  4. LE REFUS D'ARMER EST EXPLICITE. masse_g, diametre_pneu_um et
 *     rapport_final_x1000 valent 0 tant qu'ils n'ont pas ete MESURES : sans
 *     eux, toute la chaine aerodynamique (EF-609, EF-610, EF-612c) produit des
 *     chiffres faux d'un facteur inconnu. Un chiffre faux qui a l'air juste
 *     est le pire defaut possible, donc on refuse d'armer.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ DEFINITION EXACTE DU CRC32 — elle fait contrat avec l'outil PC
 *  ---------------------------------------------------------------------------
 *
 *  Le CRC32 (IEEE 802.3, `airc_crc32`) porte sur TOUS les octets du fichier,
 *  dans l'ordre, A LA SEULE EXCEPTION des octets de la ligne dont la cle est
 *  `crc32` dans la section `[integrite]`, TERMINATEUR DE LIGNE COMPRIS.
 *
 *  Autrement dit : on retire du fichier la ligne qui porte le CRC, et on
 *  calcule le CRC de ce qui reste, octet pour octet — commentaires, espaces et
 *  lignes vides inclus. Une reindentation change donc le CRC : c'est voulu, le
 *  CRC est une empreinte du FICHIER, pas des valeurs.
 *
 *  `crc32 = 0` signifie « fichier non protege » : accepte en STAND pour
 *  pouvoir travailler, REFUS D'ARMER (on ne part pas en run sur une config
 *  dont personne ne peut dire si elle a ete tronquee par un demontage a chaud
 *  de la carte SD).
 *
 *  ---------------------------------------------------------------------------
 *  C99-compatible : ce module ne touche NI au materiel, NI au systeme de
 *  fichiers. Il consomme un flux d'octets fourni par l'appelant. Consequence
 *  utile : il se compile et se teste sur PC, et se FUZZE — un fichier de
 *  configuration lu sur une carte SD est une entree potentiellement corrompue,
 *  au meme titre qu'une trame radio (ENF-304).
 *  ========================================================================= */

#ifndef AIRC_VEHICULE_CONFIG_H
#define AIRC_VEHICULE_CONFIG_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 *  Dimensions fixes — toute la memoire de ce module tient ici
 * ------------------------------------------------------------------------- */

/* Longueur utile maximale d'une ligne, terminateur exclu.
 * Mesure du 4 aout 2026 sur les fichiers livres : la ligne la plus longue de
 * `config/vehicule-A.cfg` fait 83 octets, celle de `config/terrain-GABARIT.cfg`
 * 80 octets. 160 laisse donc un facteur 1,9 pour les commentaires a venir.
 * Une ligne plus longue n'est PAS tronquee en silence : elle est comptee,
 * signalee, et elle bloque l'armement. */
#define CONFIG_LIGNE_MAX            160u

/* Taille des champs texte (nom de profil, nom de terrain). */
#define CONFIG_NOM_MAX               32u

/* Taille d'un nom de fichier annexe (secteurs, trajectoire de reference). */
#define CONFIG_FICHIER_MAX           40u

/* Nombre de noms de cles fautives conservés pour affichage et journalisation.
 * On garde les PREMIERS : l'operateur corrige de haut en bas, et le compteur
 * total dit combien il en reste. */
#define CONFIG_NB_NOMS_MEMORISES      4u

/* ---------------------------------------------------------------------------
 *  Valeurs enumerees — l'ordre EST le codage journalise dans l'en-tete de run
 *  (AircEnteteRun.mode_log, .mode_radio). Ne pas reordonner.
 * ------------------------------------------------------------------------- */
#define CONFIG_PROFIL_A_SPEEDRUN      0
#define CONFIG_PROFIL_B_TOURING       1

#define CONFIG_LOG_RAFALE             0
#define CONFIG_LOG_CONTINU            1

#define CONFIG_RADIO_CLASSIQUE        0
#define CONFIG_RADIO_MAX              1
#define CONFIG_RADIO_BALISE           2

#define CONFIG_TERRAIN_LIGNE_DROITE   0
#define CONFIG_TERRAIN_CIRCUIT        1

#define CONFIG_SENS_HORAIRE           0
#define CONFIG_SENS_ANTIHORAIRE       1

/* ---------------------------------------------------------------------------
 *  Motifs de refus d'armer — un bit par motif, un code court par bit
 *
 *  Le code court est ce qui s'affiche sur l'OLED : « C04 » se lit de loin et
 *  se retrouve dans ce fichier sans ambiguite. Le libelle l'accompagne quand
 *  la place le permet.
 * ------------------------------------------------------------------------- */
#define CONFIG_BLOC_FICHIER_ABSENT     0x00000001u  /* C01 illisible ou vide   */
#define CONFIG_BLOC_CRC_ABSENT         0x00000002u  /* C02 crc32 = 0           */
#define CONFIG_BLOC_CRC_FAUX           0x00000004u  /* C03 contenu suspect     */
#define CONFIG_BLOC_MASSE_NULLE        0x00000008u  /* C04 A_MESURER           */
#define CONFIG_BLOC_DIAMETRE_NUL       0x00000010u  /* C05 A_MESURER           */
#define CONFIG_BLOC_RAPPORT_NUL        0x00000020u  /* C06 A_MESURER           */
#define CONFIG_BLOC_CLE_INCONNUE       0x00000040u  /* C07 faute de frappe ?   */
#define CONFIG_BLOC_SECTION_INCONNUE   0x00000080u  /* C08                     */
#define CONFIG_BLOC_CLE_DUPLIQUEE      0x00000100u  /* C09 laquelle gagne ?    */
#define CONFIG_BLOC_VALEUR_INVALIDE    0x00000200u  /* C10 hors bornes / texte */
#define CONFIG_BLOC_LIGNE_TROP_LONGUE  0x00000400u  /* C11                     */
#define CONFIG_BLOC_LIGNE_MALFORMEE    0x00000800u  /* C12 ni section ni cle=  */
#define CONFIG_BLOC_SOUS_CDC           0x00001000u  /* C13 sous EF-101/102/203 */
#define CONFIG_BLOC_INCOHERENCE        0x00002000u  /* C14 valeurs qui se      */
                                                    /*     contredisent        */
#define CONFIG_BLOC_TERRAIN_INCOMPLET  0x00004000u  /* C15 gabarit non rempli  */

/* ---------------------------------------------------------------------------
 *  Profil vehicule — CDC IF-04
 *
 *  TOUTES les grandeurs sont des ENTIERS, unite dans le nom (stack.md §8bis).
 *  Aucun flottant : ni ici, ni dans le fichier, ni dans l'analyseur.
 * ------------------------------------------------------------------------- */
typedef struct {
    /* [identite] */
    char    nom[CONFIG_NOM_MAX];
    int32_t version;
    int32_t profil;                /* CONFIG_PROFIL_* — AircEnteteRun.profil_vehicule.
                                       Defaut CONFIG_PROFIL_A_SPEEDRUN (0) si absent :
                                       les fichiers livres avant ce champ restent lisibles
                                       sans que leur CRC ne bouge. */

    /* [vehicule] — parametres constants, pas des mesures de run (CDC §1.3a) */
    int32_t masse_g;              /* 0 = A_MESURER, refus d'armer            */
    int32_t diametre_pneu_um;     /* 0 = A_MESURER, refus d'armer            */
    int32_t rapport_final_x1000;  /* 0 = A_MESURER, refus d'armer            */
    int32_t nb_moteurs;
    int32_t poles_moteur;
    int32_t kv_moteur;
    int32_t cellules_pack;

    /* [incertitudes] — CDC EF-613 : toute grandeur derivee porte un
       indicateur de validite issu de ses entrees. Masse, diametre de pneu et
       rapport final entrent LINEAIREMENT dans la force puis dans le CdA
       identifie : 12 % d'erreur sur une entree ESTIMEE, c'est 12 % d'erreur
       sur le resultat publie, et rien dans un simple entier ne le distingue
       d'une mesure. Ces trois champs portent CETTE distinction.
       Unite : pour mille (meme convention que le reste du fichier), donc
       120 = +/- 12 %. Cle ABSENTE => 0 => valeur consideree MESUREE, donc
       incertitude negligeable (voir nb_cles_manquantes : non bloquant, a la
       difference d'une cle inconnue). Cle presente et non nulle => la valeur
       correspondante est une ESTIMATION, et le PC DOIT propager cette
       incertitude plutot que publier un intervalle de confiance qui l'ignore. */
    int32_t incert_masse_g_pmille;
    int32_t incert_diametre_pneu_um_pmille;
    int32_t incert_rapport_final_x1000_pmille;

    /* [acquisition] — cadences DEMANDEES. Les cadences REELLES sont relues
       aupres des pilotes et journalisees separement (EF-101c, EX-08). */
    int32_t cadence_accel_hz;
    int32_t cadence_gyro_hz;
    int32_t cadence_magneto_hz;
    int32_t cadence_gnss_hz;
    int32_t cadence_baro_hz;

    /* [log] */
    int32_t mode_log;             /* CONFIG_LOG_*      (cle « mode »)        */
    int32_t pre_declenchement_s;
    int32_t spectre_brut;         /* 0 / 1 — EF-408c                         */

    /* [radio] */
    int32_t bande_khz;
    int32_t mode_radio;           /* CONFIG_RADIO_*    (cle « mode_defaut ») */
    int32_t puissance_adaptative; /* 0 / 1 — EF-307                          */

    /* [detections] */
    int32_t seuil_impact_mg;
    int32_t seuil_decollage_ms;
    int32_t seuil_lacet_mdegs;
    int32_t confirmations;        /* EF-409 — N echantillons consecutifs     */

    /* [energie] */
    int32_t veille_apres_s;
    int32_t sommeil_apres_s;
    /* ⚠️ RENOMME LE 1er SEPTEMBRE 2026, c'etait `oled_hors_stand`.
       L'ancien nom decrivait le comportement HORS stand ; la cle commande en
       realite l'ecran AU stand — et comme la table des politiques interdit
       deja l'ecran partout ailleurs, c'est le seul endroit ou elle agit.
       Un nom qui designe l'inverse de son effet est la faute que ce projet
       combat, appliquee a un fichier de configuration.
       1 = ecran allume au stand · 0 = ecran eteint en permanence. */
    int32_t oled_au_stand;        /* 0 / 1 — EF-258                          */
    int32_t seuil_autonomie_pct;  /* EF-257                                  */
} ConfigVehicule;

/* ---------------------------------------------------------------------------
 *  Terrain — CDC IF-04b, EF-901 a EF-908
 *
 *  Coordonnees en microdegres (1 udeg ~ 11 cm) pour rester en entiers.
 * ------------------------------------------------------------------------- */
typedef struct {
    /* [identite] */
    char    nom[CONFIG_NOM_MAX];
    int32_t type;                 /* CONFIG_TERRAIN_*                        */
    int32_t version;

    /* [ligne_depart] / [ligne_arrivee] — EF-902 */
    int32_t depart_latitude_udeg;
    int32_t depart_longitude_udeg;
    int32_t depart_cap_mdeg;      /* cap de la LIGNE, pas du vehicule        */
    int32_t depart_largeur_cm;
    int32_t arrivee_latitude_udeg;
    int32_t arrivee_longitude_udeg;
    int32_t arrivee_cap_mdeg;
    int32_t arrivee_largeur_cm;

    /* [couloir] — EF-908 */
    int32_t couloir_demi_largeur_cm;
    int32_t couloir_alerte_sortie; /* 0 / 1                                  */

    /* [circuit] — EF-903, uniquement si type = circuit */
    int32_t sens_rotation;         /* CONFIG_SENS_*                          */
    int32_t nb_secteurs;
    char    fichier_secteurs[CONFIG_FICHIER_MAX];
    char    fichier_reference[CONFIG_FICHIER_MAX];
} ConfigTerrain;

/* ---------------------------------------------------------------------------
 *  Compte rendu de lecture — ce qui rend le silence impossible
 *
 *  ⚠️ Asymetrie VOULUE entre cle inconnue et cle manquante, et elle merite
 *     d'etre expliquee :
 *
 *     - une CLE INCONNUE est presque toujours une FAUTE DE FRAPPE de
 *       l'operateur. Le seuil qu'il croit avoir regle ne l'est pas, et le
 *       defaut s'applique. C'est le scenario « decider sur du faux » :
 *       => BLOQUANT.
 *
 *     - une CLE MANQUANTE est le cas normal quand le firmware evolue et
 *       ajoute un parametre : le defaut du firmware est alors la valeur
 *       voulue, et il est documente. => SIGNALE et journalise, NON bloquant.
 *
 *     Une faute de frappe produit les deux a la fois, donc elle bloque.
 * ------------------------------------------------------------------------- */
typedef struct {
    bool     fichier_lu;          /* le flux a rendu au moins un octet       */
    bool     repli_defauts;       /* ⚠️ les valeurs sont celles par defaut   */
    bool     crc_protege;         /* une ligne crc32 non nulle etait presente*/
    bool     crc_valide;
    uint32_t crc_declare;
    uint32_t crc_calcule;         /* EMPREINTE du fichier — va dans l'en-tete
                                     de run (EF-205, EF-905). On journalise
                                     le CRC CALCULE, pas le declare : c'est le
                                     seul qui decrive vraiment le contenu, y
                                     compris pour un fichier non protege. */
    uint32_t defauts_fichier;     /* bits CONFIG_BLOC_* de niveau fichier    */

    uint16_t nb_lignes;
    uint16_t nb_cles_lues;
    uint16_t nb_cles_inconnues;
    uint16_t nb_cles_manquantes;
    uint16_t nb_cles_dupliquees;
    uint16_t nb_sections_inconnues;
    uint16_t nb_valeurs_invalides;
    uint16_t nb_lignes_trop_longues;
    uint16_t nb_lignes_malformees;

    /* Noms des premieres cles FAUTIVES — inconnue, en double, ou de valeur
       refusee — dans l'ordre de rencontre. C'est ce qui s'affiche a
       l'operateur : un compteur seul ne dit pas OU corriger. */
    uint8_t  nb_fautives_memorisees;
    uint8_t  nb_manquantes_memorisees;
    char     fautives[CONFIG_NB_NOMS_MEMORISES][CONFIG_NOM_MAX];
    char     manquantes[CONFIG_NB_NOMS_MEMORISES][CONFIG_NOM_MAX];
} RapportConfig;

/* ---------------------------------------------------------------------------
 *  Source d'octets
 *
 *  Le module ne connait ni SdFat, ni FreeRTOS, ni le WiFi : il lit un flux.
 *  C'est ce qui permet de lui donner un fichier de la carte SD a bord, un
 *  tampon memoire dans les tests natifs, ou un corpus dans le fuzzer.
 *
 *  Contrat : rend le nombre d'octets ecrits dans `tampon` (0 = fin de flux),
 *  ou une valeur NEGATIVE en cas d'erreur de lecture. Une erreur de lecture
 *  n'est pas une fin de fichier : elle produit un repli annonce, pas une
 *  configuration tronquee acceptee.
 * ------------------------------------------------------------------------- */
typedef int32_t (*ConfigLireFn)(void *contexte, uint8_t *tampon, uint32_t taille_max);

/* Lecteur sur un tampon memoire — utilise par les tests natifs et par le
 * fuzzer du parseur. Aucune allocation : la structure est fournie par
 * l'appelant. */
typedef struct {
    const uint8_t *octets;
    uint32_t       taille;
    uint32_t       position;
} ConfigSourceMemoire;

int32_t config_lire_memoire(void *contexte, uint8_t *tampon, uint32_t taille_max);

/* ---------------------------------------------------------------------------
 *  API
 * ------------------------------------------------------------------------- */

/* Remplit la structure avec les valeurs par defaut DOCUMENTEES.
 *
 * ⚠️ masse_g, diametre_pneu_um et rapport_final_x1000 valent 0 et NON la
 *    valeur d'exemple du fichier livre : un defaut plausible sur une grandeur
 *    A_MESURER produirait des watts et des CdA faux sans que rien ne le dise.
 *    Zero, lui, refuse d'armer. */
void config_defauts_vehicule(ConfigVehicule *sortie);
void config_defauts_terrain(ConfigTerrain *sortie);

/* Lit un profil vehicule depuis le flux `lire`/`contexte`.
 *
 * Deroulement, dans cet ordre :
 *   1. `sortie` recoit les valeurs par defaut ;
 *   2. le flux est analyse ligne a ligne, tampon fixe, sans allocation ;
 *   3. le CRC32 est calcule (definition exacte en tete de fichier) ;
 *   4. si le fichier se declare protege et que le CRC ne correspond pas, ou
 *      si le flux est vide ou en erreur, `sortie` est REMIS aux valeurs par
 *      defaut et `rapport->repli_defauts` passe a vrai (ENF-307).
 *
 * `rapport` peut etre NULL, mais ne devrait jamais l'etre a bord : c'est lui
 * qui porte tout ce qui doit etre affiche et journalise.
 *
 * Rend le masque des motifs de refus d'armer (0 = configuration armable). */
uint32_t config_lire_vehicule(ConfigLireFn lire, void *contexte,
                              ConfigVehicule *sortie, RapportConfig *rapport);

/* Idem pour un fichier de terrain (CDC IF-04b, EF-901 a EF-905). */
uint32_t config_lire_terrain(ConfigLireFn lire, void *contexte,
                             ConfigTerrain *sortie, RapportConfig *rapport);

/* Verdicts seuls, sans relecture — utiles pour re-evaluer apres une
 * modification au stand, ou pour tester la logique sans fichier.
 * Rendent le masque des bits CONFIG_BLOC_* ; 0 signifie « armement autorise
 * par la configuration ». `rapport` peut etre NULL (les motifs de niveau
 * fichier sont alors omis du verdict). */
uint32_t config_verdict_vehicule(const ConfigVehicule *cfg, const RapportConfig *rapport);
uint32_t config_verdict_terrain(const ConfigTerrain *ter, const RapportConfig *rapport);

/* Vrai si la configuration est exploitable AU STAND malgre son verdict.
 * Un fichier non protege (crc32 = 0) reste utilisable au stand — c'est
 * exactement le cas pendant qu'on regle la voiture. Un fichier illisible, au
 * CRC faux ou porteur d'une faute de frappe ne l'est pas : ses valeurs ne
 * decrivent rien de sur. */
bool config_utilisable_au_stand(uint32_t masque_blocage);

/* Bit de poids le plus faible du masque, 0 si le masque est nul. C'est le
 * motif a afficher en premier : les motifs sont ordonnes du plus structurel
 * (fichier absent) au plus particulier. */
uint32_t config_premier_blocage(uint32_t masque_blocage);

/* Code court « C01 » … et libelle ASCII de 20 caracteres maximum, taille
 * d'une ligne d'OLED 128x64 en police 6x8. ASCII strict : l'ecran ne rend pas
 * les accents. Rendent "C00"/"" pour un bit inconnu ou nul. */
const char *config_code_blocage(uint32_t bit);
const char *config_libelle_blocage(uint32_t bit);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_VEHICULE_CONFIG_H */
