/* ===========================================================================
 *  AI_RC — auto-test au demarrage, BLOQUANT
 *
 *  CDC : EF-015 / baseline.md S15 · plan-de-build.md 4.6 · usage.md §3.1
 *        R09 (OLED de bord : etat, erreurs) · EX-08 (sources decouvertes)
 *        ENF-306 (tout mode degrade est explicite, annonce et journalise)
 *        EF-406 (detection des defauts systeme)
 *
 *  ---------------------------------------------------------------------------
 *  POURQUOI IL EST BLOQUANT
 *  ---------------------------------------------------------------------------
 *
 *  Un run de speedrun dure 10,3 s et ne se rejoue pas. Un defaut silencieux au
 *  stand coute un run entier : la voiture part, revient, et on decouvre au
 *  depouillement que la carte SD n'etait pas montee ou que la PSRAM etait a
 *  zero. L'auto-test transforme ce cout en trente secondes de stand.
 *
 *  « Bloquant » veut dire ici : tant qu'un defaut bloquant est present, la
 *  machine a etats NE SORT PAS de BOOT vers un etat armable, et l'armement
 *  est refuse. Ce n'est PAS une boucle d'attente infinie — la carte doit
 *  rester vivante pour afficher le code sur l'OLED, repondre a la console USB
 *  et laisser corriger la configuration au stand.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ CE QUE CE MODULE NE FAIT PAS, ET POURQUOI
 *  ---------------------------------------------------------------------------
 *
 *  Il ne parle a AUCUN peripherique directement. Il decrit CE QU'IL FAUT
 *  verifier, dans quel ordre, avec quel verdict ; les acces materiels lui sont
 *  fournis par une table de fonctions (`AutotestPlateforme`).
 *
 *  Ce n'est pas de la decoration architecturale, c'est une contrainte de
 *  verite : la carte des broches SPI et I2C de la T-Beam Supreme n'est PAS
 *  dans `materiel-verifie.md`. Elle n'a pas ete relevee. Ecrire ici un
 *  `SPI.begin(12, 13, 11, 10)` reviendrait a inventer une donnee materielle et
 *  a la presenter comme verifiee — exactement le defaut que ce projet refuse.
 *  Le brochage vit donc dans l'implementation de plateforme, ecrite carte en
 *  main, et ce module reste compilable et testable sur PC.
 *
 *  Les adresses I2C et l'identifiant inertiel ci-dessous, eux, SONT releves :
 *  balayage I2C du firmware d'usine, 4 aout 2026 (`materiel-verifie.md` §2).
 *  Ce sont des faits materiels cables, pas des parametres reglables — ils ne
 *  relevent donc pas d'EX-11 et n'ont rien a faire dans un fichier de config.
 *  ========================================================================= */

#ifndef AIRC_VEHICULE_AUTOTEST_H
#define AIRC_VEHICULE_AUTOTEST_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "../../commun/airc_trames.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 *  Faits materiels — releve du 4 aout 2026, materiel-verifie.md §1 et §2
 *
 *  ⚠️ DEUX BUS I2C SEPARES : capteurs sur Wire, alimentation et RTC sur Wire1.
 *     Une adresse cherchee sur le mauvais bus ne repond pas, et le diagnostic
 *     part alors dans la mauvaise direction.
 * ------------------------------------------------------------------------- */
#define AUTOTEST_ADR_QMC6310U   0x1Cu   /* magnetometre        — bus Wire  */
#define AUTOTEST_ADR_BME280     0x77u   /* pression/temp/hum   — bus Wire  */
#define AUTOTEST_ADR_OLED       0x3Cu   /* SSD1306             — bus Wire  */
#define AUTOTEST_ADR_AXP2101    0x34u   /* alimentation        — bus Wire1 */
#define AUTOTEST_ADR_PCF8563    0x51u   /* RTC                 — bus Wire1 */

/* ---------------------------------------------------------------------------
 *  A02 — IDENTITE DE LA CENTRALE INERTIELLE
 *
 *  ⚠️ TROIS VALEURS SONT EN PRESENCE, ET IL FAUT SAVOIR CE QUE CHACUNE EST.
 *
 *  Fiches QST telechargees et extraites (lot L0) :
 *      registre 0x00  WHO_AM_I     = 0x05   — identite du modele, UNE valeur
 *      registre 0x01  REVISION_ID  = 0x7C sur la variante A
 *                                    0x79 sur la variante C
 *  Le silicium de cette carte rend 0x3E au registre 0x00 (releve du 6 aout).
 *
 *  ⚠️ CE QUE CELA ETABLIT DEJA, SANS AUCUNE MESURE SUPPLEMENTAIRE :
 *  `AUTOTEST_QMI8658_ID_ATTENDU` vaut 0x7C, c'est-a-dire un REVISION_ID, alors
 *  que la primitive `qmi8658_identifiant` lit le registre 0x00. L'auto-test
 *  compare donc un WHO_AM_I a une revision. Et une revision NE PEUT PAS servir
 *  de controle d'identite : les fiches en donnent au moins deux valeurs
 *  (0x7C, 0x79) pour la meme puce — un controle qui doit accepter plusieurs
 *  valeurs ne controle rien.
 *
 *  ⚠️ CE QUE CELA N'ETABLIT PAS : ce que vaut 0x3E. Le fait que
 *  0x3E == 0x7C >> 1 est une COINCIDENCE ARITHMETIQUE, pas une conclusion.
 *  Un decalage d'un bit signerait une phase d'horloge fausse (CPOL/CPHA), mais
 *  une collision sur 256 valeurs reste possible, et 0x3E n'est ni un WHO_AM_I
 *  ni une revision connue.
 *
 *  ⚠️ LA CONSTANTE CI-DESSOUS N'EST DONC PAS RELACHEE PAR LE LOT V3.
 *  Elle ne le sera qu'apres lecture de la table des seize lectures imprimee
 *  par `[diag imu]` au demarrage (principal.cpp, section 4bis). La faire
 *  passer a 0x3E figerait un octet inexplique comme verite ; la faire passer a
 *  0x05 avant la table donnerait un auto-test qui a l'air juste pour une
 *  raison qu'on n'a pas verifiee. Dans les deux cas on remplacerait un defaut
 *  visible par un defaut silencieux.
 *
 *  En attendant, l'auto-test ne conclut rien : il RAPPORTE l'octet lu au
 *  registre 0x00 (`qmi8658_id_lu`), l'octet lu au registre 0x01
 *  (`qmi8658_revision_lue`), et refuse l'armement. Un capteur inertiel qui
 *  repond autre chose que ce qu'on attend n'est pas « probablement le bon ».
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ CE QUE LA TABLE DU 6 AOUT A ETABLI, ET CE QUE L'AUTO-TEST EN FAIT
 *  ---------------------------------------------------------------------------
 *
 *  La table a ete capturee : DOUZE lectures,
 *      {registre 0x00, registre 0x01} x {SPI_MODE0, SPI_MODE3}
 *      x {10 MHz, 1 MHz} x {vierge, apres reset MODE3, apres reset MODE0}
 *  TOUTES a 0x3E — r00 comme r01, dans les douze conditions.
 *
 *  Trois hypotheses meurent ensemble : ce n'est ni la phase d'horloge (MODE0 et
 *  MODE3 donnent le meme octet), ni la vitesse (10 MHz et 1 MHz aussi), ni un
 *  etat a reinitialiser (avant et apres reset aussi).
 *
 *  ⚠️ ET LE FAIT QUI COMMANDE : r00 = r01. Le registre 0x00 porte WHO_AM_I
 *  (0x05) et le registre 0x01 porte REVISION_ID (0x7C ou 0x79) — deux valeurs
 *  differentes sur toute variante du QMI8658. Les voir EGALES ne dit pas « la
 *  puce a repondu autre chose », cela dit QUE L'ADRESSE EMISE N'A PAS ETE PRISE
 *  EN COMPTE. Rien n'a repondu.
 *
 *  L'auto-test tire donc de cette mesure UN SEUL changement, et il ne relache
 *  rien : quand les deux registres rendent le meme octet, le verdict est
 *  AUTOTEST_E_ABSENT (« ne repond pas du tout ») et non AUTOTEST_E_INATTENDU
 *  (« repond, mais pas ce qui etait attendu »). Les deux restent BLOQUANTS.
 *  La ligne de journal cesse alors de parler de comparaison — il n'y en a pas
 *  eu — et porte « r00=r01 aucun reg. adresse ».
 *
 *  ⚠️ CE QUE CELA NE CHANGE PAS : la constante ci-dessous. Elle vaut toujours
 *  0x7C, elle designe toujours un REVISION_ID, et elle ne sera alignee sur 0x05
 *  que le jour ou une MESURE aura montre 0x05 au registre 0x00. Tant que le
 *  composant ne repond pas, la question de la valeur attendue ne se pose meme
 *  pas : on ne choisit pas la reference d'une comparaison qui n'a pas lieu.
 * ------------------------------------------------------------------------- */
/* ⚠️ RELACHEE A 0x05 LE 1er SEPTEMBRE 2026 — la condition posee ci-dessus est
 * remplie. Ce bloc disait : « elle ne le sera que le jour ou une MESURE aura
 * montre 0x05 au registre 0x00 ». La mesure existe :
 *
 *   [diag imu] ordre  LSB MODE0  r00=0x05  r01=0x7C
 *   [diag imu] ordre  LSB MODE3  r00=0x05  r01=0x7C
 *
 * WHO_AM_I = 0x05 et REVISION_ID = 0x7C (rev A), les deux valeurs exactes de
 * la fiche QST, sur deux registres independants et dans deux modes.
 *
 * ⚠️ ET LE 0x3E EST EXPLIQUE, ce que ce bloc declarait ouvert : il naissait de
 * DEUX defauts superposes, l'un et l'autre invisibles seuls.
 *   1. L'ORDRE DES BITS. Le firmware parlait MSB d'abord, le composant repond
 *      LSB d'abord. 0x3E est le MIROIR binaire de 0x7C — et non « 0x7C >> 1 »,
 *      la coincidence arithmetique notee le 6 aout, qui pointait vers une
 *      phase d'horloge et envoyait donc chercher au mauvais endroit.
 *   2. LA PREMIERE LECTURE. Le premier acces apres mise sous tension ou reset
 *      rend un octet faux ; toutes les suivantes sont bonnes. Voir la lecture
 *      a vide de `capteurs/qmi8658.cpp`.
 *
 * La comparaison porte desormais sur un WHO_AM_I, pas sur une revision — ce
 * que le bloc ci-dessus reclamait depuis le debut. */
#define AUTOTEST_QMI8658_ID_ATTENDU  0x05u

/* Faits de fiche technique, cites pour que la capture soit relisible sans le
 * document sous les yeux. Aucun d'eux n'est le critere d'aujourd'hui. */
#define AUTOTEST_QMI8658_REG_WHO_AM_I     0x00u
#define AUTOTEST_QMI8658_REG_REVISION     0x01u
#define AUTOTEST_QMI8658_WHO_AM_I_FICHE   0x05u  /* QMI8658A et QMI8658C */
#define AUTOTEST_QMI8658_REVISION_A       0x7Cu
#define AUTOTEST_QMI8658_REVISION_C       0x79u

/* ---------------------------------------------------------------------------
 *  A01 — PSRAM
 *
 *  Nominal de la puce : 8 Mo = 8 x 1024 x 1024 = 8 388 608 octets.
 *
 *  ⚠️ CE NOMINAL N'EST PAS LE CRITERE, ET LE CONFONDRE A COUTE UN FAUX
 *     BLOQUANT. `ESP.getPsramSize()` rend `total_free + total_allocated` du
 *     TAS SPIRAM, pas la capacite de la puce : l'allocateur en reserve ses
 *     structures avant que quiconque puisse lire la valeur. Releve du 6 aout,
 *     PSRAM parfaitement fonctionnelle : lu = 8 386 279, soit 2 329 octets de
 *     moins que le nominal — 0,028 %. Compare par EGALITE STRICTE, cela
 *     refusait l'armement d'une carte saine.
 *
 *  Le critere est donc un PLANCHER (decision Q3) : 8 Mio - 64 Kio.
 *
 *  ⚠️ POURQUOI 64 Kio, ET PAS PLUS NI MOINS :
 *    - 65 536 est 28 fois superieur aux 2 329 octets observes. La marge
 *      absorbe donc largement les variations de reservation d'une version
 *      d'IDF a l'autre, ce qui est exactement ce qu'on veut cesser de
 *      poursuivre a chaque montee de version ;
 *    - elle reste minuscule devant le vrai defaut vise. Ce controle existe
 *      pour attraper une PSRAM a ZERO (type memoire de compilation faux) ou
 *      une puce de 2 Mo au lieu de 8. 2 Mio = 2 097 152 octets, soit 25 % du
 *      plancher de 8 323 072 : refuse sans la moindre ambiguite.
 *      Un plancher a « 8 Mio - 4 Mio » aurait, lui, laisse passer une puce de
 *      moitie de taille, et le pre-declenchement de 10 s (EF-203) serait
 *      devenu impossible EN SILENCE.
 *
 *  Sans PSRAM, le tampon de log et le pre-declenchement (EF-203) sont
 *  impossibles. Le cas « lu = 0 » a son propre affichage : il doit se voir de
 *  loin, pas se lire dans un journal.
 * ------------------------------------------------------------------------- */
#define AUTOTEST_PSRAM_NOMINALE_OCTETS  8388608u   /* 8 Mio, capacite puce   */
#define AUTOTEST_PSRAM_MARGE_OCTETS       65536u   /* 64 Kio, voir ci-dessus */
#define AUTOTEST_PSRAM_MIN_OCTETS \
    (AUTOTEST_PSRAM_NOMINALE_OCTETS - AUTOTEST_PSRAM_MARGE_OCTETS)   /* 8323072 */

/* Ancien nom, conserve pour ne rien casser hors de ce lot. Il designe le
 * NOMINAL, jamais le critere. */
#define AUTOTEST_PSRAM_ATTENDUE_OCTETS  AUTOTEST_PSRAM_NOMINALE_OCTETS

/* Ecran de bord : SSD1306 128x64. Les textes affiches sont en ASCII strict —
 * l'ecran ne rend pas les accents. */
/* ⚠️ SIX LIGNES, PAS HUIT — et c'est une contrainte de POLICE, pas de place.
 *
 * Constate a l'ecran le 6 aout : huit lignes espacees de 8 px avec la police
 * 5x7. Les jambages qui DESCENDENT sous la ligne de base — p, g, y, q, j —
 * mordaient sur la ligne suivante. « tampon 12% cpu 3% » et « sd prete »
 * en portent tous les deux. D'ou le decalage et l'illisibilite.
 *
 * Six lignes espacees de 10 px laissent 3 px de garde sous chaque ligne de
 * base : les jambages tiennent, et le texte se lit. */
#define AUTOTEST_OLED_LIGNES     6u
#define AUTOTEST_OLED_HAUTEUR   10u   /* px entre deux lignes de base */
#define AUTOTEST_OLED_BASE0     10u   /* px, ligne de base de la ligne 0 */

/* ⚠️ LARGEUR REELLE DE L'ECRAN, 6 aout — TROISIEME PASSAGE SUR CET ECRAN,
 * et le premier ou la largeur elle-meme est mesuree plutot que devinee.
 *
 * SSD1306 128x64 : l'ECRAN fait 128 px de large, c'est un fait de silicium,
 * pas une police. `AIRC_OLED_LARGEUR_PX` ci-dessous le porte separement,
 * pour que la ligne suivante montre le calcul plutot qu'un nombre tombe du
 * ciel.
 *
 * La police, elle, est `u8g2_font_5x7_tf` — chargee depuis le fichier meme
 * qui sera lie dans le firmware (U8g2 2.35.9, .pio/libdeps/.../u8g2_fonts.c,
 * ligne 2161). Son commentaire XLFD dit tout, sans avoir besoin de l'estimer :
 *   Fontname: -Misc-Fixed-Medium-R-Normal--7-70-75-75-C-50-ISO10646-1
 * Champ SPACING = 'C' (cellule, chasse FIXE — pas proportionnelle) ; champ
 * AVGWIDTH = 50 (dixiemes de pixel) = 5,0 px. Chaque glyphe avance donc de
 * EXACTEMENT 5 px, toujours — c'est une propriete du fichier de police livre,
 * pas une mesure sur silicium, et c'est pour cela qu'elle peut se lire dans
 * le source sans attendre un flash.
 *
 * ANCIENNE VALEUR : 21 colonnes x 5 px = 105 px sur 128 -> 23 px perdus a
 * DROITE, texte cale a gauche (defaut constate le 6 aout, jamais mesure
 * avant ce lot). NOUVELLE VALEUR : 128 / 5 = 25,6 -> 25 colonnes pleines
 * (125 px), 3 px de garde — le meme esprit que les 3 px de garde sous
 * chaque ligne, juste au-dessus.
 *
 * ⚠️ CE QUE CE LOT AJOUTE POUR NE PAS SE FIER AU SEUL COMMENTAIRE DU FICHIER
 * DE POLICE : `demarrer()` (principal.cpp) appelle `s_oled.getStrWidth()` et
 * `s_oled.getMaxCharWidth()` — les fonctions que u8g2 EXPOSE pour cela, pas
 * une estimation a nous — sur la police reellement chargee, et IMPRIME le
 * resultat au boot. Le static_assert ci-dessous protege la compilation ;
 * la ligne `[boot] OLED police 5x7 : ...` protege le silicium : si les deux
 * divergent un jour (police remplacee, bibliotheque mise a jour), la capture
 * le dira avant qu'un texte ne deborde en silence. */
#define AIRC_OLED_LARGEUR_PX          128u   /* SSD1306 128x64, fait de silicium */
#define AIRC_OLED_LARGEUR_GLYPHE_PX     5u   /* u8g2_font_5x7_tf, chasse fixe, voir ci-dessus */
#define AUTOTEST_OLED_COLONNES  25u

#ifdef __cplusplus
static_assert(AUTOTEST_OLED_COLONNES * AIRC_OLED_LARGEUR_GLYPHE_PX <= AIRC_OLED_LARGEUR_PX,
              "AUTOTEST_OLED_COLONNES deborde de l'ecran 128 px avec la police 5x7 (5 px/car)");
#endif

/* ---------------------------------------------------------------------------
 *  Les verifications, dans l'ordre d'execution
 *
 *  La PSRAM passe en premier : c'est la seule dont l'echec accuse la CHAINE DE
 *  COMPILATION et non le materiel, et elle invalide toute l'architecture de
 *  log. Autant le savoir avant de lire dix capteurs.
 * ------------------------------------------------------------------------- */
typedef enum {
    AUTOTEST_V_PSRAM = 0,
    AUTOTEST_V_QMI8658,      /* inertiel, SPI  — sources accel ET gyro       */
    AUTOTEST_V_QMC6310U,     /* magnetometre, Wire                           */
    AUTOTEST_V_BME280,       /* environnement, Wire                          */
    AUTOTEST_V_OLED,         /* afficheur, Wire                              */
    AUTOTEST_V_AXP2101,      /* alimentation, Wire1                          */
    AUTOTEST_V_PCF8563,      /* RTC, Wire1                                   */
    AUTOTEST_V_GNSS,         /* le module repond (le FIX, lui, vient apres)  */
    AUTOTEST_V_SD,           /* montee ET inscriptible                       */
    AUTOTEST_V_RADIO,        /* SX1262 repond                                */
    AUTOTEST_NB_VERIFICATIONS
} AutotestVerification;

typedef enum {
    AUTOTEST_E_OK = 0,
    AUTOTEST_E_ABSENT,       /* ne repond pas du tout                        */
    AUTOTEST_E_INATTENDU,    /* repond, mais pas ce qui etait attendu        */
    AUTOTEST_E_NON_TESTE     /* ⚠️ primitive absente : verification IMPOSSIBLE.
                                Une verification impossible n'est PAS une
                                verification reussie : la source n'entre pas
                                dans le masque, l'echec est compte, et il
                                bloque si l'organe est declare bloquant. */
} AutotestEtat;

typedef enum {
    AUTOTEST_BUS_WIRE  = 0,  /* capteurs                                     */
    AUTOTEST_BUS_WIRE1 = 1   /* alimentation et RTC                          */
} AutotestBusI2c;

/* ---------------------------------------------------------------------------
 *  Acces materiel — fournis par la couche plateforme
 *
 *  Toute primitive laissee a NULL rend la verification correspondante
 *  AUTOTEST_E_NON_TESTE, donc bloquante. Seuls `oled_ligne` et `oled_effacer`
 *  peuvent manquer sans consequence : l'auto-test s'execute alors sans
 *  affichage et le resultat reste integralement dans la structure rendue.
 * ------------------------------------------------------------------------- */
typedef struct {
    void *contexte;

    /* Vrai si un peripherique acquitte a `adresse` sur `bus`. */
    bool     (*i2c_present)(void *ctx, uint8_t bus, uint8_t adresse);

    /* Lit le registre 0x00 (WHO_AM_I) du QMI8658. Rend false si l'echange SPI
       n'a pas pu avoir lieu ; sinon `*id` recoit l'octet LU, quel qu'il soit —
       c'est le module qui juge, pas la plateforme. */
    bool     (*qmi8658_identifiant)(void *ctx, uint8_t *id);

    /* Lit le registre 0x01 (REVISION_ID) du QMI8658.
       ⚠️ PUREMENT INFORMATIF, ET DELIBEREMENT PAS UN CRITERE : les fiches QST
       donnent 0x7C (variante A) et 0x79 (variante C) pour la meme puce. Ce
       qu'on en fait, c'est l'IMPRIMER a cote du registre 0x00, pour que la
       capture de recette porte les DEUX octets et permette de trancher A02
       sans refaire un flash. Peut valoir NULL : la verification A02 est alors
       inchangee, seule la revision manque a la ligne de journal. */
    bool     (*qmi8658_revision)(void *ctx, uint8_t *revision);

    /* Taille de PSRAM REELLEMENT disponible, en octets. 0 = aucune. */
    uint32_t (*psram_octets)(void *ctx);

    /* Monte la carte SD. Faux si absente ou illisible. */
    bool     (*sd_monter)(void *ctx);
    /* Ecrit un fichier temoin, le relit, le supprime. Faux si l'un des trois
       echoue : « montee » ne veut pas dire « inscriptible ». */
    bool     (*sd_test_ecriture)(void *ctx);
    /* Espace libre en kio, 0 si inconnu. Informatif : journalise, non bloquant
       — la saturation en cours de run releve d'EF-406, pas de l'auto-test. */
    uint32_t (*sd_libre_kio)(void *ctx);

    /* Interroge la radio (lecture d'un registre ou de la version). */
    bool     (*radio_repond)(void *ctx);

    /* Le GNSS emet-il sur son UART ? On teste la PRESENCE du module, pas la
       qualite du fix : le fix s'acquiert ensuite, et son absence au boot est
       normale (usage.md §3.1). */
    bool     (*gnss_repond)(void *ctx);

    /* Affichage. `ligne` 0 = haut. Le texte est deja tronque a
       AUTOTEST_OLED_COLONNES par ce module. */
    void     (*oled_ligne)(void *ctx, uint8_t ligne, const char *texte);
    void     (*oled_effacer)(void *ctx);

    /* Horloge monotone en microsecondes — CDC ENF-106, jamais un flottant. */
    uint64_t (*horloge_us)(void *ctx);
} AutotestPlateforme;

/* ---------------------------------------------------------------------------
 *  Resultat
 * ------------------------------------------------------------------------- */
typedef struct {
    const char *nom;             /* ASCII court, affichable tel quel         */
    const char *code;            /* "A01" … : ce qui s'affiche sur l'OLED    */
    uint8_t     verification;    /* AutotestVerification                     */
    uint8_t     etat;            /* AutotestEtat                             */
    bool        bloquant;        /* cet echec interdit-il d'armer ?          */
    int32_t     valeur_lue;      /* identifiant, octets, kio… -1 = sans objet*/
    int32_t     valeur_attendue; /* -1 = sans objet                          */
} AutotestLigne;

typedef struct {
    AutotestLigne lignes[AUTOTEST_NB_VERIFICATIONS];

    uint8_t  nb_echecs;
    uint8_t  nb_echecs_bloquants;

    /* Masque des sources REELLEMENT presentes, au format du registre commun.
       Il alimente `sources_presentes` de l'en-tete de run : le PC decouvre
       les sources au lieu de les supposer (CDC EX-08), et desactive
       proprement les analyses dont la source manque. */
    uint16_t sources_presentes;

    uint32_t psram_octets;       /* valeur LUE, pas la valeur attendue       */
    uint32_t sd_libre_kio;
    uint8_t  qmi8658_id_lu;         /* registre 0x00, octet brut             */
    bool     qmi8658_id_lisible;
    uint8_t  qmi8658_revision_lue;  /* registre 0x01, octet brut             */
    bool     qmi8658_revision_lisible;

    uint64_t duree_us;
    bool     armement_autorise;
} AutotestResultat;

/* ---------------------------------------------------------------------------
 *  API
 * ------------------------------------------------------------------------- */

/* Execute la sequence complete et remplit `resultat`.
 *
 * Aucune verification n'est sautee parce qu'une precedente a echoue : on veut
 * l'etat COMPLET de la carte en un seul passage, pas le premier defaut
 * rencontre. Un operateur au stand corrige tout d'un coup ou repart.
 *
 * Rend true si l'armement est autorise (equivalent a
 * `resultat->armement_autorise`). */
bool autotest_executer(const AutotestPlateforme *plateforme, AutotestResultat *resultat);

/* Restitue le resultat sur l'OLED (CDC R09, usage.md §3.1 : « son resultat est
 * lisible sur l'OLED — pas dans un log a relire »).
 *
 * Trois ecrans possibles, dans cet ordre de priorite :
 *   1. PSRAM a zero : ecran dedie, plein cadre, qui nomme la cause probable
 *      (type memoire de compilation) ;
 *   2. au moins un defaut : titre, jusqu'a cinq lignes « code + organe +
 *      etat », verdict d'armement ;
 *   3. tout va bien : titre, sources presentes, espace SD, verdict.
 *
 * Sans `oled_ligne`, la fonction ne fait rien : le resultat reste dans la
 * structure, qui est journalisee de toute facon. */
void autotest_afficher(const AutotestPlateforme *plateforme,
                       const AutotestResultat *resultat);

/* Verdict seul, recalculable sans refaire les mesures. */
bool autotest_armement_autorise(const AutotestResultat *resultat);

/* Libelles ASCII courts pour la console, le journal et l'OLED. */
const char *autotest_libelle_etat(uint8_t etat);

/* Formate une ligne de journal ASCII, sans `printf` (interdit dans le coeur 1
 * — le formatage alloue et prend un temps variable). Rend le nombre de
 * caracteres ecrits, terminateur exclu. Exemples :
 *     "A01 PSRAM    INATTENDU lu=0 mini=8323072 octets (nominal 8388608)"
 *     "A02 QMI8658  INATTENDU r00=0x3E r01=0x7C compare=r00 attendu=0x7C"
 *
 * ⚠️ LA LIGNE LA PLUS LONGUE PRODUITE ICI FAIT 80 CARACTERES : A01 en echec
 *    juste sous le plancher (lu=8323071), suffixe " BLOQUANT" compris — soit
 *    81 octets avec le terminateur. Un tampon de 80 tronquait donc d'un
 *    caractere exactement, et ce caractere etait le « T » de « BLOQUANT ».
 *    La ligne A02 du releve du 6 aout en fait 74.
 *    Le tampon de l'appelant DOIT etre
 *    dimensionne au-dela : l'ecriture est bornee et ne deborde pas, mais elle
 *    TRONQUE, et ce qu'elle tronque en premier est le mot « BLOQUANT ».
 *    principal.cpp reserve 128 octets.
 *
 * `index` doit etre < AUTOTEST_NB_VERIFICATIONS. */
uint32_t autotest_ligne_journal(const AutotestResultat *resultat, uint8_t index,
                                char *sortie, uint32_t taille);

/* Remplit un evenement de defaut systeme pret a etre journalise et emis
 * (AIRC_EVT_DEFAUT_SYS). CDC EF-410 : une detection journalise les valeurs qui
 * l'ont declenchee, afin d'etre rejugee apres coup.
 *   valeur_a = masque des verifications en echec (bit = AutotestVerification)
 *   valeur_b = masque des sources presentes
 *   seuil    = nombre d'echecs bloquants
 * Ne fait rien si l'auto-test est integralement passe. Rend true si un
 * evenement a ete produit. */
bool autotest_remplir_evenement(const AutotestResultat *resultat,
                                uint32_t t0_us, AircEvenement *evenement);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_VEHICULE_AUTOTEST_H */
