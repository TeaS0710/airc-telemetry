/* ===========================================================================
 *  AI_RC — pilote QMI8658, implementation
 *
 *  Lire l'en-tete qmi8658.h AVANT ce fichier : les quatre pieges de ce capteur
 *  (FIFO, filtre anti-repliement, convention d'axes, deux horloges) y sont
 *  expliques, et rien ici ne se comprend sans eux.
 *  ========================================================================= */

#include "qmi8658.h"

#include <Arduino.h>
#include <string.h>   /* memset : mise a zero de l'etat a l'init, uniquement */

/* ---------------------------------------------------------------------------
 *  Cartographie des registres — fiche QMI8658A/C
 *
 *  ⚠️ Ces adresses sont l'hypothese la plus fragile du pilote. Elles ne sont
 *     pas crues sur parole : init() RELIT chaque registre ecrit, et l'autotest
 *     FIFO verifie que le compteur progresse au rythme attendu. Une erreur de
 *     cartographie fait donc echouer l'initialisation au premier flash, au lieu
 *     de produire des chiffres qui ont l'air justes.
 * ------------------------------------------------------------------------- */
#define REG_WHO_AM_I      0x00u
#define REG_REVISION      0x01u
#define REG_CTRL1         0x02u   /* interface : auto-increment, endianness    */
#define REG_CTRL2         0x03u   /* accelerometre : pleine echelle + ODR      */
#define REG_CTRL3         0x04u   /* gyroscope    : pleine echelle + ODR       */
#define REG_CTRL5         0x06u   /* filtres passe-bas                         */
#define REG_CTRL7         0x08u   /* activation des capteurs                   */
#define REG_CTRL8         0x09u   /* detection de mouvement (toutes eteintes)  */
#define REG_CTRL9         0x0Au   /* commandes hote                            */
/* ⚠️ STATUSINT — le registre qui manquait pour dialoguer avec CTRL9.
   Fiche QMI8658A Rev D : bit 7 « CmdDone », leve par le composant quand la
   commande ecrite dans CTRL9 a ete EXECUTEE. */
#define REG_STATUSINT     0x2Du
#define STATUSINT_CMD_DONE 0x80u
#define CMD_ACK           0x00u   /* CTRL_CMD_ACK */

#define REG_FIFO_WTM      0x13u
#define REG_FIFO_CTRL     0x14u
#define REG_FIFO_CNT      0x15u
#define REG_FIFO_STATUS   0x16u
#define REG_FIFO_DATA     0x17u
#define REG_TIMESTAMP     0x30u   /* compteur 24 bits, 3 octets, LSB d'abord   */
#define REG_TEMP          0x33u
#define REG_RESET         0x60u

#define CMD_RST_FIFO      0x04u
#define CMD_REQ_FIFO      0x05u

#define RESET_MOTIF       0xB0u   /* valeur de reset logiciel, fiche §RESET    */
/* Fiche QMI8658A Rev D §5.9 (Table 28) et §7.4 : apres un reset REUSSI, le
   registre 0x4D vaut 0x80. La fiche precise qu'il « could be overwritten after
   later operations » : on ne fait donc RIEN d'autre entre le reset et sa
   lecture. */
#define REG_RST_RESULT    0x4Du
#define RST_RESULT_VAL    0x80u

/* FIFO_STATUS */
#define FIFO_ST_CNT_MSB   0x03u
#define FIFO_ST_OVERFLOW  0x20u
#define FIFO_ST_FULL      0x80u

/* CTRL1 : bit6 = auto-increment d'adresse (indispensable a la lecture en
 * rafale), bit5 = 0 pour du petit-boutiste, bit7 = 0 pour du SPI 4 fils.
 * Les broches d'interruption restent en haute impedance : ce pilote fonctionne
 * par scrutation du FIFO, il n'a pas besoin d'INT1. */
#define CTRL1_VALEUR      0x40u

/* CTRL7 : accelerometre + gyroscope actifs, rien d'autre. */
#define CTRL7_VALEUR      0x03u

/* CTRL8 : aucune detection de mouvement embarquee. Le CDC EF-411 veut des
 * GRANDEURS et des FAITS, pas des conclusions du capteur : les detections sont
 * calculees a bord, avec les valeurs qui les declenchent journalisees. */
#define CTRL8_VALEUR      0x00u

/* ---------------------------------------------------------------------------
 *  Tables de codage
 * ------------------------------------------------------------------------- */

/* ODR, en hertz, index = code registre.
 * Les codes 7 et 8 valent 62,5 et 31,25 Hz : des cadences NON ENTIERES. Ce
 * pilote les REFUSE (voir odr_vers_code) — le format journalise une cadence
 * entiere, et publier « 62 » pour 62,5 Hz serait une valeur fausse presentee
 * comme juste. Elles sont de toute facon sous EF-102. */
/* ⚠️⚠️ CE TABLEAU ETAIT UNE INVENTION — corrige le 1er septembre 2026, fiche
 * en main.
 *
 * Il valait { 8000, 4000, 2000, 1000, 500, 250, 125 }. Ce n'est AUCUNE des
 * deux colonnes de la fiche. La Table 23 (CTRL2, aODR<3:0>) donne DEUX
 * colonnes, et le choix depend du mode :
 *
 *   code   « Accel only »      « 6DOF »
 *   0000       N/A              7174,4 Hz
 *   0001       N/A              3587,2 Hz
 *   0010       N/A              1793,6 Hz
 *   0011      1000              896,8 Hz
 *   0100       500              448,4 Hz
 *   0101       250              224,2 Hz
 *   0110       125              112,1 Hz
 *   0111       62,5              56,05 Hz
 *   1000      31,25             28,025 Hz
 *
 * L'ancien tableau prenait trois puissances de deux inventees pour les codes
 * 0 a 2, puis recopiait la colonne « Accel only » pour la suite. Or ce pilote
 * tourne en 6DOF (CTRL7_VALEUR = 0x03, accelerometre ET gyroscope) : c'est la
 * SECONDE colonne qui s'applique.
 *
 * ⚠️ CE QUE CELA COUTAIT : demander 4 kHz tombait sur le code 0001, annonce
 * « 4000 » — pour un capteur reellement cadence a 3587,2 Hz. Une valeur fausse
 * presentee comme juste, dans le champ qui fonde toute la chaine
 * d'acquisition, ET sous le plancher de 4 kHz d'EF-101. Personne ne l'aurait
 * vu dans un log : le chiffre etait rond.
 *
 * ⚠️ UNITE : le milli-hertz, et ce n'est pas du zele. Les cadences reelles ne
 * sont pas entieres (7174,4 · 3587,2 · 896,8 …). Le commentaire d'origine
 * refusait deja de publier « 62 » pour 62,5 Hz, au motif exact qu'une cadence
 * arrondie est une valeur fausse presentee comme juste. La meme regle
 * interdit de publier « 7174 » pour 7174,4. On garde donc la precision a la
 * source, et on n'arrondit qu'au seul endroit ou un champ 16 bits l'impose —
 * en le disant. */
static const uint32_t k_odr_mhz[] = {
    7174400u,   /* code 0000 */
    3587200u,   /* code 0001 */
    1793600u,   /* code 0010 */
     896800u,   /* code 0011 */
     448400u,   /* code 0100 */
     224200u,   /* code 0101 */
     112100u,   /* code 0110 */
      56050u,   /* code 0111 */
      28025u    /* code 1000 */
};
#define K_ODR_NB (sizeof k_odr_mhz / sizeof k_odr_mhz[0])

/* Pleines echelles accelerometre, en g. */
static const uint8_t k_accel_fs_g[] = { 2u, 4u, 8u, 16u };
#define K_ACCEL_FS_NB (sizeof k_accel_fs_g / sizeof k_accel_fs_g[0])

/* Pleines echelles gyroscope, en degres par seconde. */
static const uint16_t k_gyro_fs_dps[] = { 16u, 32u, 64u, 128u, 256u, 512u, 1024u, 2048u };
#define K_GYRO_FS_NB (sizeof k_gyro_fs_dps / sizeof k_gyro_fs_dps[0])

/* Bande passante du filtre passe-bas, en MILLIPOURCENTS de l'ODR.
 * Fiche QMI8658, registre CTRL5 : 2,66 % / 3,63 % / 5,39 % / 13,37 %.
 * En millipourcents pour rester en entiers (ENF-106 : aucun flottant). */
static const uint16_t k_lpf_millipourcent[4] = { 2660u, 3630u, 5390u, 13370u };

/* Codes de taille du FIFO, index = code registre FIFO_CTRL bits [3:2]. */
static const uint16_t k_fifo_taille[4] = { 16u, 32u, 64u, 128u };

/* ===========================================================================
 *  Acces au bus — toutes les transactions du pilote passent par ici
 * ========================================================================= */

static inline SPISettings reglages_spi(const Qmi8658 *e)
{
    /* Mode 0 : le QMI8658 accepte les modes 0 et 3. Le mode 0 est celui du
       SX1262 et de la carte SD, qui partagent ce bus — un seul mode sur le bus
       supprime une source d'erreur a la reconfiguration. */
    /* ⚠️ MSBFIRST — ET J'AI EU TORT LE 1er SEPTEMBRE AU MATIN.
     *
     * J'ai ecrit ici, en grand, que ce composant repondait en LSB d'abord et
     * que c'etait « la cle du defaut A02 ». C'ETAIT FAUX, et le releve de
     * 16 h 03 le montre sans appel — meme carte, meme binaire, huit
     * combinaisons imprimees d'affilee :
     *     MSB MODE0  r00=0x05  r01=0x7C     <- les valeurs de la fiche
     *     LSB MODE0  r00=0x05  r01=0x7C     <- LES MEMES
     * Les deux ordres rendent le meme octet. L'ordre des bits ne discrimine
     * RIEN sur ce bus, et il n'a donc jamais rien explique.
     *
     * D'ou venait l'erreur : le releve de 15 h 24, sur lequel j'ai conclu,
     * donnait MSB=0x3E et LSB=0x05. La difference etait REELLE a cet
     * instant-la — mais elle ne venait pas de l'ordre des bits, elle venait de
     * l'ETAT DANS LEQUEL LE COMPOSANT SE TROUVAIT, qui depend de ce que les
     * passes de diagnostic precedentes lui avaient envoye (⚠️ voir la reserve
     * en fin de commentaire). J'ai pris une correlation d'un seul releve pour
     * une cause. C'est exactement la faute que ce dossier a deja commise le
     * 6 aout avec « 0x3E == 0x7C >> 1 », et je l'ai refaite.
     *
     * La valeur retenue est donc celle de la FICHE, pas celle d'un releve :
     * QMI8658A Rev D §14.2.1, verbatim « Data is delivered MSB first ». C'est
     * aussi ce qu'emploie SensorLib (lewisxhe), la bibliotheque ecrite par
     * l'auteur des cartes LilyGO, sur ce composant et cette carte.
     *
     * MODE0 : la fiche annonce l'auto-detection de la polarite (0 et 3), et
     * MODE0 est le mode du reste du bus partage.
     *
     * ⚠️ CE QUI RESTE INEXPLIQUE, et qu'il ne faut pas enterrer : la carte a
     * change de comportement entre deux captures a BINAIRE IDENTIQUE (15 h 26
     * rend 0x3E, 15 h 28 rend 0x05). Tant que cela n'est pas compris, toute
     * reussite ici peut etre transitoire. La mesure qui trancherait est une
     * coupure d'alimentation complete suivie d'une lecture de la passe
     * « pre-sd ». */
    /*
 * ⚠️ CONTRADICTION NON RESOLUE, ET ELLE RESTE ECRITE ICI.
 * La fiche QMI8658A (Rev D §14.2.1) dit « Data is delivered MSB first », et
 * SensorLib — la bibliotheque de l'auteur des cartes LilyGO — emploie
 * MSBFIRST sur ce composant. LA MESURE DIT AUTRE CHOSE, et elle le dit
 * beaucoup :
 *
 *   capture 15 h 24   MSB -> 0x3E        LSB -> 0x05 / 0x7C
 *   capture 16 h 03   MSB -> 0x05        LSB -> 0x05 / 0x7C
 *   capture 17 h xx   MSB -> 0x3E        LSB -> 0x05 / 0x7C   (32 lectures,
 *                     quatre passes, parfaitement coherentes)
 *
 * LSBFIRST n'est faux dans AUCUNE capture. MSBFIRST est faux dans deux sur
 * trois. Le choix se fait donc sur ce qui est mesure, pas sur ce qui est
 * suppose — mais SANS pretendre expliquer pourquoi, parce que personne ne le
 * peut aujourd'hui.
 *
 * ⚠️ Et la capture de 16 h 03 n'est pas un bruit qu'on ecarte : elle prouve
 * que la reponse de ce composant DEPEND DE SON ETAT, pas seulement des
 * reglages du bus. Tant que cet etat n'est pas identifie, toute reussite ici
 * peut etre transitoire, et ce commentaire doit rester. La mesure qui
 * trancherait : coupure d'alimentation complete (USB + batterie, 30 s) puis
 * relecture de la passe « pre-sd » a froid, plusieurs fois d'affilee.
 */
    return SPISettings(e->cfg.frequence_spi_hz, LSBFIRST, SPI_MODE0);
}

static void ecrire_registre(Qmi8658 *e, uint8_t reg, uint8_t valeur)
{
    e->cfg.spi->beginTransaction(reglages_spi(e));
    digitalWrite(e->cfg.broche_cs, LOW);
    e->cfg.spi->transfer((uint8_t)(reg & 0x7Fu));   /* bit 7 a 0 = ecriture */
    e->cfg.spi->transfer(valeur);
    digitalWrite(e->cfg.broche_cs, HIGH);
    e->cfg.spi->endTransaction();
}

static void lire_registres(Qmi8658 *e, uint8_t reg, uint8_t *dest, size_t nb)
{
    e->cfg.spi->beginTransaction(reglages_spi(e));
    digitalWrite(e->cfg.broche_cs, LOW);
    e->cfg.spi->transfer((uint8_t)(reg | 0x80u));   /* bit 7 a 1 = lecture */
    for (size_t i = 0; i < nb; ++i) {
        dest[i] = e->cfg.spi->transfer(0x00u);
    }
    digitalWrite(e->cfg.broche_cs, HIGH);
    e->cfg.spi->endTransaction();
}

/* ⚠️ LECTURE EN RAFALE — TRANSFERT GROUPE, ET C'EST LA CORRECTION D'ENF-103.
 *
 * `lire_registres` transfere OCTET PAR OCTET, et sur Arduino-ESP32 chaque
 * `SPI.transfer(uint8_t)` est UNE TRANSACTION MATERIELLE COMPLETE
 * (`esp32-hal-spi.c`, `spiTransferByteNL` : `usr_mosi_dbitlen = 7`, puis
 * attente de fin). L'horloge s'arrete entre chaque octet, et le processeur
 * attend a chaque fois. C'est sans importance pour lire un registre ; c'est
 * ruineux pour vider un FIFO.
 *
 * ⚠️ MESURE QUI L'A DESIGNE : une fois la centrale enfin vivante a 7174,4 Hz,
 * la charge du coeur temps reel est montee a 80 %, contre les 30 % qu'exige
 * CDC ENF-103. Le defaut ne pouvait pas se voir avant : le composant etait
 * muet, la tache d'acquisition ne lisait rien.
 *
 * `transferBytes` fait le meme echange en UNE transaction, le materiel
 * enchainant les octets sans repasser par le processeur. L'ordre des bits et
 * le mode restent ceux de `beginTransaction` — c'est le meme peripherique,
 * configure une seule fois.
 *
 * Reserve honnete : cette fonction n'est employee QUE pour le FIFO. Les
 * lectures de registre restent sur le chemin octet par octet, qui est celui
 * mesure comme bon sur ce composant ; on ne change pas deux choses a la fois. */
static void lire_rafale(Qmi8658 *e, uint8_t reg, uint8_t *dest, size_t nb)
{
    if (nb == 0u) { return; }
    e->cfg.spi->beginTransaction(reglages_spi(e));
    digitalWrite(e->cfg.broche_cs, LOW);
    e->cfg.spi->transfer((uint8_t)(reg | 0x80u));   /* bit 7 a 1 = lecture */
    e->cfg.spi->transferBytes(NULL, dest, (uint32_t)nb);
    digitalWrite(e->cfg.broche_cs, HIGH);
    e->cfg.spi->endTransaction();
}

static uint8_t lire_registre(Qmi8658 *e, uint8_t reg)
{
    uint8_t v = 0u;
    lire_registres(e, reg, &v, 1u);
    return v;
}

/* Ecrit puis RELIT. Rend false si la relecture differe : c'est ce controle qui
 * transforme une erreur de cartographie de registres en echec d'init visible,
 * plutot qu'en donnee fausse silencieuse. */
/* ⚠️ LE RESET EST VERIFIE, PLUS ATTENDU — 1er septembre 2026.
 *
 * Le pilote faisait : ecrire 0xB0 en 0x60, `delay(15)`, puis configurer.
 * 15 ms EST LE MAXIMUM ANNONCE PAR LA FICHE (Rev D §7.4, « It takes maximum
 * 15ms »), donc une attente sans une once de marge — et surtout JAMAIS
 * VERIFIEE. Un reset inacheve rendait l'ecriture de configuration suivante
 * muette, et l'echec ressortait sous le nom d'un AUTRE defaut : « relecture
 * registre fausse ». Une attente aveugle ne rate pas bruyamment, elle rate en
 * accusant quelqu'un d'autre.
 *
 * La fiche donne le controle, il suffisait de le lire : « The register 0x4D
 * will equals to 0x80 if there is a successful reset » (§7.4). On scrute donc
 * 0x4D, et on ne fait RIEN d'autre entre-temps — la meme section previent que
 * 0x4D « could be overwritten after later operations ».
 *
 * 60 ms de plafond = quatre fois le maximum de la fiche. Depasser cela n'est
 * plus de la patience, c'est un defaut a annoncer. Et `reset_essais` est
 * publie : c'est la grandeur qui dira si 15 ms etaient tenables ou non, et
 * elle ne pouvait pas exister tant que l'attente etait aveugle. */
/* ⚠️ LA POIGNEE DE MAIN CTRL9 — ELLE MANQUAIT, ET C'EST POURQUOI LE FIFO
 * RESTAIT VIDE.
 *
 * Le pilote ecrivait sa commande dans CTRL9 et passait a la suite. La fiche
 * QMI8658A Rev D (§5.10) decrit un protocole en QUATRE temps, pas un :
 *   1. ecrire la commande dans CTRL9 ;
 *   2. attendre que le composant leve CmdDone (STATUSINT bit 7) — c'est LUI
 *      qui dit quand il a fini, et la duree depend de la commande ;
 *   3. acquitter en ecrivant CTRL_CMD_ACK (0x00) dans CTRL9 ;
 *   4. attendre que CmdDone retombe.
 * « The host must acknowledge this by writing CTRL_CMD_ACK (0x00) to CTRL9
 * register ». Sans les temps 2 a 4, la commande suivante arrive sur un
 * composant qui n'a pas fini la precedente, et rien ne se passe.
 *
 * MESURE QUI L'A DESIGNE : `fifo attendus=64 lus=0`. Toutes les ecritures de
 * configuration se relisaient pourtant conformes — le composant etait bien
 * configure, il n'executait simplement jamais les commandes FIFO.
 *
 * Rend false sur expiration plutot que de continuer en aveugle : une commande
 * non executee qui passe pour executee est precisement la valeur fausse
 * d'apparence juste que ce projet refuse. */
static bool commande_ctrl9(Qmi8658 *e, uint8_t commande)
{
    ecrire_registre(e, REG_CTRL9, commande);

    /* ⚠️ SCRUTATION A LA MICROSECONDE, PAS A LA MILLISECONDE — corrige le
     * 1er septembre 2026, quelques heures apres avoir ete introduite par moi.
     *
     * Cette poignee de main scrutait avec `delay(1)`. Elle coutait donc AU
     * MINIMUM 2 ms par appel — une pour voir CmdDone monter, une pour le voir
     * retomber — quelle que soit la vitesse reelle du composant. C'est sans
     * consequence au demarrage. Mais `CMD_REQ_FIFO` est appelee A CHAQUE
     * LECTURE DU FIFO, donc a chaque tour de la boucle d'acquisition, qui a
     * une echeance de 1 ms.
     *
     * MESURE : la boucle est tombee a 163 tours/s au lieu de ~1000, avec
     * 4846 us de travail par tour, et la charge du coeur temps reel a atteint
     * 79 % contre les 30 % d'ENF-103. Le correctif d'hier soir etait devenu le
     * defaut du jour.
     *
     * Le plafond total reste 100 ms — 2000 x 50 us — donc aucune commande
     * lente n'est coupee plus tot qu'avant. Seule la GRANULARITE change : on
     * rend la main des que le composant a fini, au lieu d'attendre le
     * prochain tick du systeme. */
    /* ⚠️ ON REGARDE AVANT D'ATTENDRE. Les deux boucles temporisaient
     * SYSTEMATIQUEMENT avant leur premiere lecture, donc payaient 50 us x 2
     * meme quand le composant avait deja fini — ce qui est le cas courant sur
     * une commande aussi legere que REQ_FIFO. Sur un chemin parcouru a chaque
     * milliseconde, une temporisation inutile n'est pas une precaution, c'est
     * une echeance manquee. */
    bool vu = ((lire_registre(e, REG_STATUSINT) & STATUSINT_CMD_DONE) != 0u);
    for (uint16_t i = 0u; i < 2000u && !vu; ++i) {
        delayMicroseconds(50);
        vu = ((lire_registre(e, REG_STATUSINT) & STATUSINT_CMD_DONE) != 0u);
    }
    if (!vu) { return false; }

    /* 2. acquitter, puis attendre que le drapeau retombe. */
    ecrire_registre(e, REG_CTRL9, CMD_ACK);
    if ((lire_registre(e, REG_STATUSINT) & STATUSINT_CMD_DONE) == 0u) {
        return true;
    }
    for (uint16_t i = 0u; i < 2000u; ++i) {
        delayMicroseconds(50);
        if ((lire_registre(e, REG_STATUSINT) & STATUSINT_CMD_DONE) == 0u) {
            return true;
        }
    }
    return false;
}

static bool reset_verifie(Qmi8658 *e) __attribute__((unused));
static bool reset_verifie(Qmi8658 *e)
{
    ecrire_registre(e, REG_RESET, RESET_MOTIF);
    for (uint8_t essai = 1u; essai <= 30u; ++essai) {
        delay(2);
        e->diag.reset_resultat = lire_registre(e, REG_RST_RESULT);
        e->diag.reset_essais   = essai;
        if (e->diag.reset_resultat == RST_RESULT_VAL) { return true; }
    }
    e->echec = QMI8658_E_RESET;
    return false;
}

static bool ecrire_et_verifier(Qmi8658 *e, uint8_t reg, uint8_t valeur)
{
    ecrire_registre(e, reg, valeur);
    delayMicroseconds(50);
    uint8_t relu = lire_registre(e, reg);
    if (relu != valeur) {
        e->echec = QMI8658_E_RELECTURE;
        e->registre_fautif = reg;
        /* ⚠️ LES DEUX OCTETS SONT CONSERVES, et c'est ce qui manquait pour
           diagnostiquer : « relecture fausse » seul ne dit pas si l'ecriture a
           ete IGNOREE (on relit alors le defaut du registre), si PERSONNE ne
           repond (0x00), ou si l'adressage est faux (autre chose). Trois
           causes opposees sous un seul message. */
        e->valeur_ecrite = valeur;
        e->valeur_relue  = relu;
        return false;
    }
    return true;
}

/* ===========================================================================
 *  Aides de codage
 * ========================================================================= */

/* Rend le code registre de la plus petite cadence SUPERIEURE OU EGALE a celle
 * demandee, ou -1 si aucune ne convient. Superieure ou egale et non « la plus
 * proche » : les cadences du CDC sont des PLANCHERS (EF-101 « >= 4 kHz »,
 * EF-102 « >= 1 kHz »). Arrondir vers le bas violerait l'exigence en silence. */
static int odr_vers_code(uint16_t hz_demande)
{
    const uint32_t mhz_demande = (uint32_t)hz_demande * 1000u;
    int meilleur = -1;
    for (size_t i = 0; i < K_ODR_NB; ++i) {
        if (k_odr_mhz[i] >= mhz_demande) {
            if (meilleur < 0 || k_odr_mhz[i] < k_odr_mhz[meilleur]) {
                meilleur = (int)i;
            }
        }
    }
    return meilleur;
}

static int accel_fs_vers_code(uint8_t g)
{
    for (size_t i = 0; i < K_ACCEL_FS_NB; ++i) {
        if (k_accel_fs_g[i] == g) { return (int)i; }
    }
    return -1;
}

static int gyro_fs_vers_code(uint16_t dps)
{
    for (size_t i = 0; i < K_GYRO_FS_NB; ++i) {
        if (k_gyro_fs_dps[i] == dps) { return (int)i; }
    }
    return -1;
}

static int fifo_taille_vers_code(uint16_t ech)
{
    for (size_t i = 0; i < 4u; ++i) {
        if (k_fifo_taille[i] == ech) { return (int)i; }
    }
    return -1;
}

uint16_t qmi8658_bande_passante_hz(uint16_t odr_hz, uint8_t mode_lpf)
{
    if (mode_lpf > 3u) { return 0u; }
    /* bande = odr x pourcentage. Le millipourcent evite le flottant :
       4000 x 13370 / 100000 = 534 Hz. */
    uint32_t b = ((uint32_t)odr_hz * (uint32_t)k_lpf_millipourcent[mode_lpf]) / 100000u;
    return (uint16_t)b;
}

const char *qmi8658_texte_echec(Qmi8658Echec code)
{
    switch (code) {
        case QMI8658_OK:                return "ok";
        case QMI8658_E_CONFIG_INVALIDE: return "config invalide";
        case QMI8658_E_BUS_MUET:        return "bus SPI muet";
        case QMI8658_E_RESET:           return "reset non confirme (0x4D)";
        case QMI8658_E_IDENTITE:        return "WHO_AM_I inattendu";
        case QMI8658_E_RELECTURE:       return "relecture registre fausse";
        case QMI8658_E_FIFO_INCOHERENT: return "compteur FIFO incoherent";
        case QMI8658_E_PAS_INITIALISE:  return "pilote non initialise";
        case QMI8658_E_AUCUN_REGISTRE:  return "r00=r01 aucun registre adresse";
        default:                        return "inconnu";
    }
}

/* ===========================================================================
 *  Orientation
 * ========================================================================= */

void qmi8658_orientation_defaut(OrientationCapteur *o)
{
    if (o == NULL) { return; }
    /* Rotation de 180 degres autour de X : Z-HAUT (fiche MEMS) -> Z-BAS (repere
       corps du projet). Voir §3 de qmi8658.h. */
    o->axe_capteur[0] = 0; o->signe[0] = +1;   /* x avant  =  +x capteur */
    o->axe_capteur[1] = 1; o->signe[1] = -1;   /* y droite =  -y capteur */
    o->axe_capteur[2] = 2; o->signe[2] = -1;   /* z bas    =  -z capteur */
}

bool qmi8658_orientation_valide(const OrientationCapteur *o)
{
    if (o == NULL) { return false; }
    bool vu[3] = { false, false, false };
    for (int i = 0; i < 3; ++i) {
        if (o->axe_capteur[i] < 0 || o->axe_capteur[i] > 2) { return false; }
        if (o->signe[i] != 1 && o->signe[i] != -1)          { return false; }
        if (vu[o->axe_capteur[i]])                          { return false; }
        vu[o->axe_capteur[i]] = true;
    }
    return true;
}

void qmi8658_vers_corps(const OrientationCapteur *o,
                        const int16_t brut[3], int32_t corps[3])
{
    if (o == NULL || brut == NULL || corps == NULL) { return; }
    for (int i = 0; i < 3; ++i) {
        /* int32_t et non int16_t : -(-32768) n'est pas representable sur
           16 bits. Saturer serait BORNER une valeur (ENF-301) — et precisement
           l'echantillon d'impact, celui qui compte. */
        corps[i] = (int32_t)o->signe[i] * (int32_t)brut[o->axe_capteur[i]];
    }
}

bool qmi8658_verifier_orientation(const Qmi8658 *e, const int16_t accel_brut[3],
                                  uint16_t tolerance_pmille, uint8_t *motif)
{
    if (motif != NULL) { *motif = 0u; }
    if (e == NULL || accel_brut == NULL || !e->initialise) { return false; }

    int32_t corps[3];
    qmi8658_vers_corps(&e->cfg.orientation, accel_brut, corps);

    const int64_t g_lsb = (int64_t)e->diag.lsb_par_g;
    const int64_t tol   = (g_lsb * (int64_t)tolerance_pmille) / 1000;

    /* 1. norme ~ 1 g : sans cela, le vehicule n'est pas au repos et rien de ce
          qui suit n'a de sens. Comparaison des CARRES, pas de racine : ni
          flottant, ni fonction transcendante (ENF-106). */
    int64_t n2 = (int64_t)corps[0] * corps[0]
               + (int64_t)corps[1] * corps[1]
               + (int64_t)corps[2] * corps[2];
    int64_t bas  = (g_lsb - tol) * (g_lsb - tol);
    int64_t haut = (g_lsb + tol) * (g_lsb + tol);
    if (n2 < bas || n2 > haut) {
        if (motif != NULL) { *motif = 1u; }
        return false;
    }

    /* 2. vehicule a plat : teste AVANT le signe de Z, sinon une voiture posee
          sur le flanc serait diagnostiquee « signe Z faux ». */
    int64_t ax = (corps[0] < 0) ? -(int64_t)corps[0] : (int64_t)corps[0];
    int64_t ay = (corps[1] < 0) ? -(int64_t)corps[1] : (int64_t)corps[1];
    if (ax > tol || ay > tol) {
        if (motif != NULL) { *motif = 3u; }
        return false;
    }

    /* 3. LE controle qui compte : en repere Z-BAS, la force specifique au
          repos vaut (0, 0, -g). Un +g ici veut dire que la conversion de
          convention est fausse, et que toute attitude produite a partir de ce
          log sera plausible et fausse. */
    int64_t ecart_z = corps[2] + g_lsb;      /* nul si corps_z == -g */
    if (ecart_z < 0) { ecart_z = -ecart_z; }
    if (ecart_z > tol) {
        if (motif != NULL) { *motif = 2u; }
        return false;
    }

    return true;
}

/* ===========================================================================
 *  Configuration par defaut
 * ========================================================================= */

void qmi8658_config_defaut(Qmi8658Config *c)
{
    if (c == NULL) { return; }

    c->spi              = NULL;   /* a fournir : aucune broche devinee ici */
    c->broche_cs        = -1;
    c->frequence_spi_hz = 10000000u;   /* 10 MHz, fiche : 15 MHz maximum */

    c->odr_accel_hz = 4000u;      /* EF-101 */
    c->odr_gyro_hz  = 1000u;      /* EF-102 */

    c->pleine_echelle_accel_g  = 16u;    /* ecrete en speedrun, c'est acquis */
    c->pleine_echelle_gyro_dps = 2048u;

    /* ⚠️ Defaut = filtre ACTIF au mode le plus large. Il ne satisfait PAS
       EF-101 (534 Hz a 4 kHz, il en faudrait 1700) et le diagnostic le dira.
       C'est le defaut SUR : sans anti-repliement, le decoupage ESC se replie
       dans la bande utile et devient indiscernable d'une raie reelle. Entre
       « une raie manquante » et « une raie fausse », le CDC tranche pour la
       raie manquante (EF-100b : signaler, jamais produire un chiffre faux). */
    c->lpf_accel_actif = true;
    c->lpf_accel_mode  = 3u;
    c->lpf_gyro_actif  = true;
    c->lpf_gyro_mode   = 3u;

    c->bande_passante_exigee_hz = 1700u;   /* EF-101, ordre electrique au pic */

    c->fifo_taille_ech = 128u;    /* 32 ms de marge a 4 kHz */
    c->fifo_seuil_ech  = 64u;     /* lecture toutes les 16 ms a 4 kHz */
    c->autotest_fifo   = true;

    c->ticks_par_seconde_nominal = 0u;   /* inconnu : mesure contre la PPS */

    qmi8658_orientation_defaut(&c->orientation);

    c->identite_attendue = 0x05u;
    c->fige_seuil_blocs  = AIRC_FIGE_SEUIL_DEFAUT;
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

static bool config_coherente(const Qmi8658Config *c)
{
    if (c == NULL || c->spi == NULL || c->broche_cs < 0)      { return false; }
    if (c->frequence_spi_hz == 0u || c->frequence_spi_hz > 15000000u) { return false; }
    if (odr_vers_code(c->odr_accel_hz) < 0)                   { return false; }
    if (odr_vers_code(c->odr_gyro_hz)  < 0)                   { return false; }
    if (accel_fs_vers_code(c->pleine_echelle_accel_g) < 0)    { return false; }
    if (gyro_fs_vers_code(c->pleine_echelle_gyro_dps) < 0)    { return false; }
    if (c->lpf_accel_mode > 3u || c->lpf_gyro_mode > 3u)      { return false; }
    if (fifo_taille_vers_code(c->fifo_taille_ech) < 0)        { return false; }
    if (c->fifo_seuil_ech > c->fifo_taille_ech)               { return false; }
    if (!qmi8658_orientation_valide(&c->orientation))         { return false; }
    return true;
}

/* Autotest du compteur FIFO — voir le commentaire de qmi8658_init dans le .h.
 * Bloque `duree_ms`. Rend false si le compte lu s'ecarte de plus de 25 % du
 * compte predit par l'ODR. */
static bool autotest_fifo(Qmi8658 *e, uint16_t odr_hz)
{
    /* Duree choisie pour remplir environ la moitie du FIFO : assez pour que
       l'ecart soit significatif, pas assez pour deborder (un debordement
       plafonnerait le compte et masquerait justement l'erreur qu'on cherche). */
    uint32_t cible_ech = (uint32_t)e->cfg.fifo_taille_ech / 2u;
    if (cible_ech < 8u) { cible_ech = 8u; }
    uint32_t duree_ms = (cible_ech * 1000u) / (uint32_t)odr_hz;
    if (duree_ms < 5u) { duree_ms = 5u; }

    /* ⚠️ LA FENETRE EST MESUREE, PLUS SUPPOSEE — 1er septembre 2026.
     *
     * Le test remettait le FIFO a zero, attendait `duree_ms`, puis comparait le
     * compte a `odr x duree_ms`. Il supposait donc que le seul temps ecoule
     * etait celui du `delay`. C'est faux : la poignee de main CTRL9 (attente de
     * CmdDone, acquittement, attente de retombee) prend plusieurs
     * millisecondes, et a 7174,4 Hz chaque milliseconde vaut 43 mots de FIFO.
     * Le banc trouvait `attendus=342 lus=468` et accusait le capteur.
     *
     * On borne donc la fenetre par deux horodatages reels, pris au plus pres
     * des deux commandes qui l'ouvrent et la ferment. Un banc qui compare une
     * mesure a une duree SUPPOSEE ne mesure pas le capteur : il mesure son
     * propre modele du temps. */
    (void)commande_ctrl9(e, CMD_RST_FIFO);
    const uint32_t t0_us = micros();
    delay((unsigned long)duree_ms);

    const uint32_t t1_us = micros();
    (void)commande_ctrl9(e, CMD_REQ_FIFO);
    const uint32_t fenetre_us = t1_us - t0_us;
    uint8_t cnt[2] = { 0u, 0u };
    /* En rafale : deux octets adjacents, une seule transaction au lieu de
       trois. Sur le chemin parcouru a chaque milliseconde, chaque transaction
       evitee compte (voir `lire_rafale`). */
    lire_rafale(e, REG_FIFO_CNT, cnt, 2u);      /* CNT puis STATUS, adjacents */
    uint16_t lus = (uint16_t)(((uint16_t)(cnt[1] & FIFO_ST_CNT_MSB) << 8) | cnt[0]);

    /* ⚠️ L'UNITE DU COMPTEUR — corrigee le 1er septembre 2026, fiche en main.
     *
     * Ce test comparait un nombre de JEUX D'ECHANTILLONS a ce que rend
     * FIFO_SMPL_CNT. La fiche QMI8658A §8.4 dit ce que compte ce registre, et
     * ce ne sont pas des jeux : « The FIFO Sample Count is a 10-bit value and
     * stored in FIFO_SMPL_CNT and FIFO_STATUS[1:0], UNIT IS WORD (two bytes) »,
     * avec la formule `FIFO_Sample_Count (in byte) = 2 * (msb*256 + lsb)`.
     *
     * En 6DOF, un jeu d'echantillons porte six grandeurs de 16 bits
     * (ax, ay, az, gx, gy, gz) — donc SIX MOTS. Le test comparait des jeux a
     * des mots et trouvait un facteur six : `attendus=64 lus=420`. Le capteur
     * etait juste ; c'est le banc qui comptait dans la mauvaise unite.
     *
     * ⚠️ Un banc qui se trompe d'unite ne se contente pas de rater : il
     * accuse le materiel. Celui-ci a fait declarer « compteur FIFO
     * incoherent » sur une centrale qui fonctionnait. */
    const uint32_t mots_par_jeu = 6u;   /* 6DOF : 6 grandeurs de 16 bits */
    uint32_t attendus = (uint32_t)(((uint64_t)odr_hz * (uint64_t)fenetre_us
                                    * (uint64_t)mots_par_jeu) / 1000000ull);
    e->diag.autotest_ech_attendus = (uint16_t)attendus;
    e->diag.autotest_ech_lus      = lus;

    /* Vidange de ce qui a servi au test : on ne veut pas que ces echantillons
       partent dans le premier bloc du run avec un horodatage faux. */
    (void)commande_ctrl9(e, CMD_RST_FIFO);
    delay(2);

    if (attendus == 0u) { return false; }
    uint32_t marge = attendus / 4u;             /* +/-25 % */
    if (marge < 2u) { marge = 2u; }
    return (lus + marge >= attendus) && (lus <= attendus + marge);
}

bool qmi8658_init(Qmi8658 *e, const Qmi8658Config *cfg)
{
    if (e == NULL) { return false; }

    /* Remise a zero complete de l'etat : une init ratee ne doit pas laisser
       trainer les compteurs d'une session precedente. */
    memset(e, 0, sizeof *e);
    e->echec = QMI8658_OK;

    if (!config_coherente(cfg)) {
        e->echec = QMI8658_E_CONFIG_INVALIDE;
        return false;
    }
    e->cfg = *cfg;

    pinMode(e->cfg.broche_cs, OUTPUT);
    digitalWrite(e->cfg.broche_cs, HIGH);

    /* --- identite D ABORD, reset ensuite --------------------------------- */
    /* ⚠️ L'IDENTITE EST LUE AVANT LE RESET — INVERSE LE 1er SEPTEMBRE 2026.
     *
     * L'ordre etait : reset, 15 ms, puis lecture. Il rendait 0x3E/0x3E la ou
     * une lecture SANS ECRITURE PREALABLE, meme composant, meme vitesse, meme
     * mode, meme ordre de bits, rend 0x05/0x7C — les valeurs exactes de la
     * fiche. C'est la seule difference restante entre le chemin de l'auto-test
     * (qui lit juste) et celui-ci (qui ecrivait d'abord).
     *
     * ⚠️ CE QUI EST ETABLI : une ecriture qui precede immediatement la premiere
     * lecture empeche cette lecture d'aboutir. Mesure, reproductible.
     * ⚠️ CE QUI NE L'EST PAS : pourquoi. Aucune source lue ne le documente, et
     * l'ordre des bits complique le tableau — en LSB d'abord l'octet emis part
     * lui aussi renverse, donc le reset n'ecrivait probablement PAS ce qu'il
     * croyait ecrire. Ne pas inventer d'explication ici ; le lot suivant devra
     * verifier ce que le reset ecrit reellement, et relire 0x4D (= 0x80 apres
     * un reset reussi, fiche §5.9) pour le prouver au lieu de le supposer.
     *
     * Lire l'identite d'abord est de toute facon le bon ordre : on verifie a
     * qui l'on parle AVANT de lui envoyer un ordre. */
    uint8_t qui = lire_registre(e, REG_WHO_AM_I);
    uint8_t rev = lire_registre(e, REG_REVISION);
    e->diag.who_am_i = qui;
    e->diag.revision = rev;

    /* --- PAS DE RESET LOGICIEL, ET C'EST UNE MESURE QUI LE DIT ------------
     *
     * ⚠️ LE RESET LOGICIEL TUE LA LIAISON AVEC CE COMPOSANT. Releve du
     * 1er septembre 2026, avec le reset rendu verifiable :
     *
     *     [boot] QMI8658 : r00=0x05 r01=0x7C          <- avant : il repond
     *     [boot] QMI8658 : reset 0x4D=0x00 en 30 essai(s) ;
     *                      who_am_i apres reset=0x00  <- apres : plus rien
     *
     * 0x4D ne vaut jamais 0x80 (fiche Rev D §7.4, le controle de reussite),
     * meme apres 60 ms — quatre fois le maximum annonce — et le WHO_AM_I passe
     * de 0x05 a 0x00. Le composant ne repond plus du tout.
     *
     * ⚠️ CE QUE CE RESET COUTAIT, ET PENDANT UN MOIS : il etait suivi d'un
     * `delay(15)` aveugle, puis de la premiere ecriture de configuration. Comme
     * la puce etait deja muette, cette ecriture ne portait pas, et l'echec
     * ressortait sous le nom d'un AUTRE defaut — « relecture registre fausse ».
     * Une attente non verifiee ne rate pas bruyamment : elle rate en accusant
     * quelqu'un d'autre.
     *
     * POURQUOI S'EN PASSER EST LICITE, et non un contournement : la fiche
     * Rev D §7.1 (Table 32, « Power-On Default ») dit que dans cet etat
     * « Digital interfaces remain on allowing communication with the device.
     * All configuration register values are preserved ». Rien n'exige un reset
     * pour configurer. Et ce pilote ECRIT PUIS RELIT chacun des registres qui
     * l'interessent (CTRL1..CTRL8, `ecrire_et_verifier`) : il ne depend donc
     * d'aucun etat initial suppose, il impose le sien et le verifie.
     *
     * ⚠️ CE QUI N'EST PAS EXPLIQUE : pourquoi 0xB0 en 0x60 rend la puce muette
     * alors que la fiche l'annonce recevable « from any modes » (§5.9). Le fait
     * est mesure et reproductible ; le mecanisme ne l'est pas. `reset_verifie`
     * est CONSERVEE, non appelee, pour que la mesure soit rejouable d'une
     * ligne le jour ou on voudra reprendre la question. */

    /* ⚠️ RELIRE L'IDENTITE APRES LE RESET, et c'est un temoin, pas une
       precaution. Un releve du 1er septembre montre que selon le mode dans
       lequel le reset est emis, les lectures qui suivent changent de reponse.
       Si `who_am_i_apres_reset` differe de celui lu avant, le reset a casse le
       lien — et on le saura par cette ligne au lieu de le deviner trois
       ecritures plus loin. */
    e->diag.who_am_i_apres_reset = lire_registre(e, REG_WHO_AM_I);

    if (qui == 0x00u || qui == 0xFFu) {
        /* MISO colle : pas de capteur, mauvaise broche CS, ou bus non demarre.
           Un WHO_AM_I a 0x00 ou 0xFF n'est pas « une autre puce », c'est
           l'absence de reponse — et le distinguer evite de faire chercher une
           erreur de reference la ou il y a une erreur de cablage. */
        e->echec = QMI8658_E_BUS_MUET;
        return false;
    }

    /* ⚠️ CE CONTROLE PASSE AVANT L'IDENTITE, ET C'EST L'ORDRE QUI COMPTE.
       WHO_AM_I (0x05) et REVISION_ID (0x7C ou 0x79) sont differents sur toutes
       les variantes. Les voir EGAUX etablit que l'adresse emise n'a pas ete
       prise en compte : l'octet rendu ne se rapporte a aucun registre, et il
       n'y a donc rien a comparer a quoi que ce soit. Conclure « identite
       inattendue » ici, ce serait publier une reponse la ou il n'y en a pas eu.
       Voir le commentaire de QMI8658_E_AUCUN_REGISTRE dans qmi8658.h. */
    if (qui == rev) {
        e->echec = QMI8658_E_AUCUN_REGISTRE;
        return false;
    }

    if (qui != e->cfg.identite_attendue) {
        e->echec = QMI8658_E_IDENTITE;
        return false;
    }

    /* --- cadences --------------------------------------------------------- */
    int code_odr_a = odr_vers_code(e->cfg.odr_accel_hz);
    int code_odr_g = odr_vers_code(e->cfg.odr_gyro_hz);

    /* ⚠️ SUBSTITUTION ANNONCEE — ENF-306.
       Le FIFO du QMI8658 empile un ENSEMBLE par periode d'echantillonnage,
       accelerometre et gyroscope confondus. Deux ODR differents rendraient
       l'appariement des deux voies dans le flux ambigu — et un appariement
       ambigu, c'est une vitesse angulaire attribuee au mauvais instant.
       On aligne donc le gyroscope sur l'accelerometre, JAMAIS l'inverse :
       aligner vers le bas violerait EF-101. Le gyroscope tourne alors plus vite
       que demande, ce qui satisfait EF-102 (« >= 1 kHz ») avec de la marge.
       Cout : 32 ko/s de plus, sans consequence sur les marges de PSRAM.
       La cadence REELLE part dans l'en-tete de run (EF-101c) ; le PC la
       decouvre au lieu de la supposer (EX-08). */
    e->diag.odr_gyro_demande_hz = e->cfg.odr_gyro_hz;
    if (code_odr_g != code_odr_a) {
        code_odr_g = code_odr_a;
        e->diag.odr_gyro_aligne_sur_accel = true;
    }

    int code_fs_a = accel_fs_vers_code(e->cfg.pleine_echelle_accel_g);
    int code_fs_g = gyro_fs_vers_code(e->cfg.pleine_echelle_gyro_dps);

    /* ⚠️ ARRONDI FORCE, ET C'EST LE SEUL ENDROIT. Ces deux champs sont des
       uint16_t en hertz ; les cadences reelles ne sont pas entieres. On arrondit
       AU PLUS PROCHE et on publie la valeur exacte a cote, en milli-hertz, pour
       que personne n'ait a deviner ce qui a ete perdu. 7174,4 Hz devient donc
       7174 Hz ici, et 7174400 mHz dans le champ voisin. */
    e->diag.odr_accel_reel_mhz     = k_odr_mhz[code_odr_a];
    e->diag.odr_gyro_reel_mhz      = k_odr_mhz[code_odr_g];
    e->diag.odr_accel_reel_hz      = (uint16_t)((k_odr_mhz[code_odr_a] + 500u) / 1000u);
    e->diag.odr_gyro_reel_hz       = (uint16_t)((k_odr_mhz[code_odr_g] + 500u) / 1000u);
    e->diag.pleine_echelle_accel_g  = e->cfg.pleine_echelle_accel_g;
    e->diag.pleine_echelle_gyro_dps = e->cfg.pleine_echelle_gyro_dps;

    /* --- verdict EF-101, calcule et journalise ---------------------------- */
    e->diag.lpf_accel_actif = e->cfg.lpf_accel_actif;
    e->diag.bande_passante_accel_hz =
        e->cfg.lpf_accel_actif
            ? qmi8658_bande_passante_hz(e->diag.odr_accel_reel_hz, e->cfg.lpf_accel_mode)
            : 0u;
    e->diag.bande_passante_gyro_hz =
        e->cfg.lpf_gyro_actif
            ? qmi8658_bande_passante_hz(e->diag.odr_gyro_reel_hz, e->cfg.lpf_gyro_mode)
            : 0u;
    e->diag.ef101_sans_anti_repliement = !e->cfg.lpf_accel_actif;
    e->diag.ef101_satisfaite =
        e->cfg.lpf_accel_actif &&
        (e->diag.bande_passante_accel_hz >= e->cfg.bande_passante_exigee_hz);

    /* --- seuils d'ecretage, en unites BRUTES ------------------------------
       ⚠️ Pourquoi PAS airc_verifier_accel() / airc_verifier_gyro() ici :
       ces fonctions prennent une echelle ENTIERE en mg/LSB. A +/-16 g l'echelle
       vaut 16000/32768 = 0,488 mg/LSB, non representable en entier ; l'arrondi
       a 0 ferait rendre AIRC_Q_SOURCE_ABSENTE (capteur muet) a un capteur
       parfaitement vivant. On garde donc les CONSTANTES du noyau partage —
       elles restent la seule definition du seuil — et on les convertit une fois
       pour toutes en unites brutes, ou la comparaison est EXACTE :

           seuil_lsb = seuil_mg x 32768 / (pleine_echelle_g x 1000)
           accel  : 15500 x 32768 / 16000  = 31744 LSB  (15,5 g)
           gyro   : 2000  x 32768 / 2048   = 32000 LSB  (2000 deg/s)

       Le noyau reste la source du seuil ; seule l'unite de comparaison change. */
    {
        int64_t s = ((int64_t)AIRC_ACCEL_ECRETAGE * 32768)
                  / ((int64_t)e->cfg.pleine_echelle_accel_g * 1000);
        if (s > 32767) { s = 32767; }
        e->diag.seuil_ecretage_accel_lsb = (int32_t)s;

        int64_t sg = (((int64_t)AIRC_GYRO_ECRETAGE / 1000) * 32768)
                   / (int64_t)e->cfg.pleine_echelle_gyro_dps;
        if (sg > 32767) { sg = 32767; }
        e->diag.seuil_ecretage_gyro_lsb = (int32_t)sg;

        e->diag.lsb_par_g = 32768 / (int32_t)e->cfg.pleine_echelle_accel_g;
    }

    /* --- ecriture des registres, chacun RELU ------------------------------ */
    e->ctrl2_ecrit = (uint8_t)(((uint8_t)code_fs_a << 4) | (uint8_t)code_odr_a);
    e->ctrl3_ecrit = (uint8_t)(((uint8_t)code_fs_g << 4) | (uint8_t)code_odr_g);
    e->ctrl5_ecrit = (uint8_t)(((uint8_t)(e->cfg.lpf_gyro_mode  & 0x03u) << 5)
                             | (e->cfg.lpf_gyro_actif  ? 0x10u : 0x00u)
                             | ((uint8_t)(e->cfg.lpf_accel_mode & 0x03u) << 1)
                             | (e->cfg.lpf_accel_actif ? 0x01u : 0x00u));

    int code_taille = fifo_taille_vers_code(e->cfg.fifo_taille_ech);
    /* Mode 2 = flux continu : le capteur continue d'echantillonner quand le
       FIFO est plein, en ecrasant le plus ancien. Le mode « arret sur plein »
       gelerait l'acquisition jusqu'a la prochaine lecture — c'est-a-dire qu'un
       retard de 40 ms du coeur 0 couterait la suite du run. Ici il ne coute que
       les echantillons les plus anciens, et le drapeau de debordement le dit. */
    e->fifo_ctrl_ecrit = (uint8_t)(((uint8_t)code_taille << 2) | 0x02u);

    if (!ecrire_et_verifier(e, REG_CTRL1,     CTRL1_VALEUR))       { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL2,     e->ctrl2_ecrit))     { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL3,     e->ctrl3_ecrit))     { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL5,     e->ctrl5_ecrit))     { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL8,     CTRL8_VALEUR))       { return false; }
    if (!ecrire_et_verifier(e, REG_FIFO_WTM,
                            (uint8_t)(e->cfg.fifo_seuil_ech & 0xFFu))) { return false; }
    if (!ecrire_et_verifier(e, REG_FIFO_CTRL, e->fifo_ctrl_ecrit))  { return false; }
    if (!ecrire_et_verifier(e, REG_CTRL7,     CTRL7_VALEUR))       { return false; }

    e->octets_par_ech = QMI8658_OCTETS_PAR_ECH_6DOF;

    /* Le capteur a besoin de quelques periodes pour que sa chaine analogique et
       son filtre s'etablissent. Sans cette attente, les premiers echantillons
       sont des transitoires de mise en route — des valeurs, mais pas des
       mesures. */
    delay(20);

    /* --- autotest du compteur FIFO ---------------------------------------- */
    if (e->cfg.autotest_fifo) {
        if (!autotest_fifo(e, e->diag.odr_accel_reel_hz)) {
            e->echec = QMI8658_E_FIFO_INCOHERENT;
            return false;
        }
    } else {
        (void)commande_ctrl9(e, CMD_RST_FIFO);
        delay(2);
    }

    for (int i = 0; i < 6; ++i) {
        airc_fige_init(&e->fige[i], e->cfg.fige_seuil_blocs);
    }

    e->initialise = true;
    return true;
}

/* ===========================================================================
 *  Horodatage du capteur
 * ========================================================================= */

/* Lit le compteur 24 bits et le recolle sur 64 bits. Le recollage est
 * indispensable : a quelques kilohertz, 2^24 ticks font quelques dizaines de
 * minutes — soit exactement la duree d'une session touring. */
static uint64_t lire_ticks(Qmi8658 *e)
{
    uint8_t t[3];
    lire_registres(e, REG_TIMESTAMP, t, 3u);
    uint32_t brut = (uint32_t)t[0] | ((uint32_t)t[1] << 8) | ((uint32_t)t[2] << 16);

    if (!e->ticks_amorces) {
        e->ticks_amorces    = true;
        e->ticks_precedents = brut;
        e->ticks_cumules    = brut;
        return e->ticks_cumules;
    }

    uint32_t delta = (brut - e->ticks_precedents) & 0x00FFFFFFu;
    e->ticks_precedents = brut;
    e->ticks_cumules   += delta;
    return e->ticks_cumules;
}

/* ===========================================================================
 *  Lecture du FIFO
 * ========================================================================= */

uint16_t qmi8658_lire_fifo(Qmi8658 *e, Qmi8658Bloc *bloc, uint64_t maintenant_us)
{
    if (e == NULL || bloc == NULL) { return 0u; }
    if (!e->initialise) {
        e->echec = QMI8658_E_PAS_INITIALISE;
        return 0u;
    }

    bloc->nb              = 0u;
    bloc->drapeaux_accel  = AIRC_Q_OK;
    bloc->drapeaux_gyro   = AIRC_Q_OK;
    bloc->ticks_valides   = false;
    bloc->t_local_us      = maintenant_us;
    bloc->ticks_capteur   = 0u;

    /* --- combien y a-t-il a lire ? ---------------------------------------- */
    (void)commande_ctrl9(e, CMD_REQ_FIFO);

    uint8_t cnt[2];
    lire_rafale(e, REG_FIFO_CNT, cnt, 2u);         /* CNT (0x15), STATUS (0x16) */

    /* ⚠️ CE COMPTEUR EST EN MOTS DE DEUX OCTETS, PAS EN ECHANTILLONS — et
     * l'oublier ici a empeche la centrale de produire LE MOINDRE echantillon.
     *
     * Fiche QMI8658A §8.4, verbatim : « The FIFO Sample Count is a 10-bit value
     * and stored in FIFO_SMPL_CNT and FIFO_STATUS[1:0], unit is word (two
     * bytes) ». En 6DOF un jeu porte six grandeurs de 16 bits, donc SIX MOTS.
     *
     * Le code comparait ce compte EN MOTS a `fifo_taille_ech`, qui est une
     * profondeur EN JEUX (128). Un FIFO plein annonce 768 mots : la garde
     * « incoherence » se declenchait donc a CHAQUE tour, remettait le FIFO a
     * zero et rendait 0. Vu de l'exterieur : auto-test vert au demarrage,
     * capteur configure, cadence correcte — et zero echantillon, pour toujours.
     *
     * ⚠️ ET C'EST LA MEME ERREUR QUE J'AVAIS DEJA CORRIGEE DANS `autotest_fifo`
     * QUELQUES HEURES PLUS TOT. Corriger une unite a UN des deux endroits qui
     * l'emploient, c'est laisser le defaut entier avec la moitie de son
     * symptome en moins — et c'est ce qui a fait croire que « la centrale
     * acquiert » alors qu'elle ne produisait rien. La conversion est desormais
     * faite UNE FOIS, ici, au plus pres de la lecture du registre. */
    const uint16_t dispo_mots   = (uint16_t)(((uint16_t)(cnt[1] & FIFO_ST_CNT_MSB) << 8)
                                             | cnt[0]);
    const uint16_t mots_par_ech = (uint16_t)(e->octets_par_ech / 2u);
    uint16_t dispo  = (mots_par_ech > 0u) ? (uint16_t)(dispo_mots / mots_par_ech) : 0u;
    uint8_t  statut = cnt[1];
    e->diag.dernier_dispo_mots = dispo_mots;
    e->diag.dernier_statut_fifo = statut;
    e->diag.nb_appels_fifo++;

    if (dispo == 0u) { return 0u; }

    /* ⚠️ LE SEUIL LOGICIEL EST SUPPRIME, ET IL CONTREDISAIT SON PROPRE
     * COMMENTAIRE. Celui-ci annonce « lecture NON BLOQUANTE — on n'attend
     * jamais que le FIFO se remplisse, c'est le coeur 1 qui decide quand », et
     * la ligne juste en dessous faisait exactement l'inverse : elle refusait de
     * lire tant que le FIFO n'avait pas atteint 64 jeux.
     *
     * ⚠️ CE QUE CELA COUTAIT : TOUT. Mesure du 2 septembre 2026 —
     *     FIFO brut=342 mots -> 57 jeux,  seuil=64
     * Le FIFO plafonne autour de 57 jeux et le seuil en exige 64 : la condition
     * etait TOUJOURS vraie, la fonction rendait TOUJOURS 0. La centrale
     * s'identifiait, se configurait, passait son auto-test FIFO au demarrage —
     * et ne produisait pas un seul echantillon. Auto-test au vert, zero donnee :
     * exactement le mode de defaillance que ce projet combat.
     *
     * Rien ne justifie ce seuil cote logiciel. Le coeur 1 passe toutes les
     * millisecondes ; ce qu'il trouve, il le prend. Le seuil materiel
     * (REG_FIFO_WTM) reste ecrit, il sert l'interruption, pas cette lecture.
     *
     * ⚠️ CE QUI RESTE INEXPLIQUE, et qu'il ne faut pas enterrer : pourquoi le
     * FIFO plafonne vers 342 mots alors que `fifo_taille_ech` vaut 128 jeux
     * (768 mots). Le fait est mesure ; le mecanisme ne l'est pas. Le compte
     * brut est publie dans `diag.dernier_dispo_mots` avec le statut du FIFO,
     * pour que la question reste posee au lieu de disparaitre. */
    if (dispo == 0u) { return 0u; }

    /* Incoherence : le compteur annonce plus que la profondeur du FIFO. On ne
       publie RIEN — un tampon partiellement rempli d'octets de rang inconnu
       produirait des echantillons plausibles et faux. On remet le FIFO a zero
       et on le compte (ENF-306 : le manque est trace, pas comble). */
    if (dispo > e->cfg.fifo_taille_ech) {
        e->diag.nb_lectures_incoherentes++;
        (void)commande_ctrl9(e, CMD_RST_FIFO);
        bloc->drapeaux_accel |= AIRC_Q_SOURCE_ABSENTE;
        bloc->drapeaux_gyro  |= AIRC_Q_SOURCE_ABSENTE;
        return 0u;
    }

    if (dispo > QMI8658_BLOC_ECH_MAX) { dispo = QMI8658_BLOC_ECH_MAX; }

    /* --- transfert ------------------------------------------------------- */
    size_t octets = (size_t)dispo * (size_t)e->octets_par_ech;
    /* ⚠️ RAFALE, PAS OCTET PAR OCTET — voir `lire_rafale`. C'est ce seul appel
       qui faisait passer la charge du coeur temps reel a 80 %. */
    lire_rafale(e, REG_FIFO_DATA, e->tampon, octets);

    /* ⚠️ REMETTRE LE FIFO EN MODE ECRITURE — SANS CETTE LIGNE IL NE SE REMPLIT
     * PLUS JAMAIS.
     *
     * Fiche QMI8658A Rev D, §5.10.6.3, verbatim : « After reading the FIFO
     * data, host must set FIFO_CTRL.FIFO_rd_mode to 0 by write the FIFO_CTRL
     * register, which will cause the FIFO_STATUS.FIFO_WTM/FIFO_FULL to be
     * cleared ». Et Table 24, FIFO_CTRL bit 7 : « This bit is automatically set
     * by using a CTRL9 command. It must be cleared again [...] so that filling
     * data to the FIFO can resume. »
     *
     * CMD_REQ_FIFO bascule donc le FIFO en mode LECTURE, et il y reste tant que
     * l'hote ne l'en sort pas. Le pilote ne l'en sortait jamais.
     *
     * MESURE : 1 seul bloc lu (56 echantillons, gravite correcte) sur 5078
     * interrogations, puis `FIFO brut = 0 mots` pour toujours. Le capteur avait
     * livre ses donnees une fois et attendait qu'on le relance.
     *
     * `fifo_ctrl_ecrit` porte deja le bit 7 a zero — c'est la valeur de
     * configuration ecrite a l'init. La reecrire telle quelle suffit. */
    ecrire_registre(e, REG_FIFO_CTRL, e->fifo_ctrl_ecrit);

    /* Horodatage capteur pris IMMEDIATEMENT apres le transfert : c'est l'ancre
       du bloc, appariee a `maintenant_us` fourni par l'appelant. */
    bloc->ticks_capteur = lire_ticks(e);
    bloc->ticks_valides = true;

    /* --- de-entrelacement + detection d'ecretage -------------------------- */
    const int32_t seuil_a = e->diag.seuil_ecretage_accel_lsb;
    const int32_t seuil_g = e->diag.seuil_ecretage_gyro_lsb;
    bool ecrete_a = false;
    bool ecrete_g = false;

    for (uint16_t i = 0; i < dispo; ++i) {
        const uint8_t *p = &e->tampon[(size_t)i * e->octets_par_ech];

        /* Petit-boutiste : CTRL1 bit BE laisse a 0, et relu a l'init. */
        int16_t ax = (int16_t)((uint16_t)p[0]  | ((uint16_t)p[1]  << 8));
        int16_t ay = (int16_t)((uint16_t)p[2]  | ((uint16_t)p[3]  << 8));
        int16_t az = (int16_t)((uint16_t)p[4]  | ((uint16_t)p[5]  << 8));
        int16_t gx = (int16_t)((uint16_t)p[6]  | ((uint16_t)p[7]  << 8));
        int16_t gy = (int16_t)((uint16_t)p[8]  | ((uint16_t)p[9]  << 8));
        int16_t gz = (int16_t)((uint16_t)p[10] | ((uint16_t)p[11] << 8));

        /* ⚠️ ENF-301 : la valeur est recopiee TELLE QUELLE, ecretee ou non.
           ⚠️ ENF-303 : aucun controle de vitesse de variation. Un impact reel
              passe de 1 g a 16 g en un echantillon ; un tel controle
              supprimerait l'instant le plus important du run. */
        bloc->ax[i] = ax; bloc->ay[i] = ay; bloc->az[i] = az;
        bloc->gx[i] = gx; bloc->gy[i] = gy; bloc->gz[i] = gz;

        int32_t va[3] = { ax, ay, az };
        for (int k = 0; k < 3; ++k) {
            int32_t v = (va[k] < 0) ? -va[k] : va[k];
            if (v >= seuil_a) { ecrete_a = true; }
        }
        int32_t vg[3] = { gx, gy, gz };
        for (int k = 0; k < 3; ++k) {
            int32_t v = (vg[k] < 0) ? -vg[k] : vg[k];
            if (v >= seuil_g) { ecrete_g = true; }
        }
    }

    bloc->nb = dispo;

    if (ecrete_a) { bloc->drapeaux_accel |= AIRC_Q_ECRETE; e->diag.nb_blocs_ecretes_accel++; }
    if (ecrete_g) { bloc->drapeaux_gyro  |= AIRC_Q_ECRETE; e->diag.nb_blocs_ecretes_gyro++;  }

    /* --- debordement du FIFO --------------------------------------------- */
    if ((statut & (FIFO_ST_OVERFLOW | FIFO_ST_FULL)) != 0u) {
        e->diag.nb_debordements_fifo++;
        bloc->drapeaux_accel |= AIRC_Q_DEFAUT_TEMPOREL;
        bloc->drapeaux_gyro  |= AIRC_Q_DEFAUT_TEMPOREL;
    }

    /* --- valeur figee : un capteur vivant bruite TOUJOURS ----------------- */
    {
        /* Deux criteres complementaires : un bloc entierement constant (bus
           mort a l'instant meme) et une constance qui dure sur plusieurs blocs
           (capteur bloque, detecte par le noyau partage). */
        bool bloc_constant = (dispo > 1u);
        for (uint16_t i = 1; i < dispo && bloc_constant; ++i) {
            if (bloc->ax[i] != bloc->ax[0] || bloc->ay[i] != bloc->ay[0] ||
                bloc->az[i] != bloc->az[0]) { bloc_constant = false; }
        }
        if (bloc_constant) { bloc->drapeaux_accel |= AIRC_Q_FIGE; }

        const int16_t dernier[6] = { bloc->ax[dispo - 1u], bloc->ay[dispo - 1u],
                                     bloc->az[dispo - 1u], bloc->gx[dispo - 1u],
                                     bloc->gy[dispo - 1u], bloc->gz[dispo - 1u] };
        for (int k = 0; k < 6; ++k) {
            if (airc_fige_maj(&e->fige[k], dernier[k])) {
                if (k < 3) { bloc->drapeaux_accel |= AIRC_Q_FIGE; }
                else       { bloc->drapeaux_gyro  |= AIRC_Q_FIGE; }
            }
        }
    }

    /* --- cadence moyenne du bloc, EF-103 ---------------------------------- */
    if (e->bloc_precedent && maintenant_us > e->t_local_precedent_us) {
        uint64_t ecart = maintenant_us - e->t_local_precedent_us;
        uint32_t moyen = (uint32_t)(ecart / (uint64_t)dispo);
        uint32_t nominal = 1000000u / (uint32_t)e->diag.odr_accel_reel_hz;
        /* Controle sur la MOYENNE du bloc, et c'est ce qui est verifiable a ce
           niveau : la regularite INTRA-bloc est garantie par le sequenceur du
           capteur, pas par nous. Ce controle attrape l'ODR mal programme, le
           bloc manque et la derive grossiere — pas la gigue echantillon par
           echantillon, qui se verifie au depouillement (EF-103, methode T). */
        uint16_t d = airc_verifier_cadence(moyen, nominal);
        if (d != AIRC_Q_OK) {
            e->diag.nb_defauts_temporels++;
            bloc->drapeaux_accel |= d;
            bloc->drapeaux_gyro  |= d;
        }
    }

    /* --- comptage cumule et estimation des pertes ------------------------- */
    e->diag.nb_blocs_lus++;
    e->diag.nb_echantillons_lus += dispo;

    if (!e->bloc_precedent) {
        e->t_local_origine_us = maintenant_us;
    } else if (maintenant_us > e->t_local_origine_us) {
        /* Estimation CUMULEE, et non bloc a bloc : bloc a bloc, l'ecart de
           frontiere (+/-1 echantillon) s'accumulerait en un chiffre faux. En
           cumule, ce qui n'est pas lu maintenant est lu au bloc suivant, et il
           ne reste que les pertes reelles. C'est une ESTIMATION, et le nom du
           champ le dit. */
        uint64_t ecoule = maintenant_us - e->t_local_origine_us;
        uint64_t attendus = (ecoule * (uint64_t)e->diag.odr_accel_reel_hz) / 1000000u;
        if (attendus > (uint64_t)e->diag.nb_echantillons_lus) {
            uint64_t manque = attendus - (uint64_t)e->diag.nb_echantillons_lus;
            e->diag.nb_echantillons_perdus_estimes = (uint32_t)manque;
        }
    }

    e->t_local_precedent_us = maintenant_us;
    e->bloc_precedent       = true;

    return dispo;
}

bool qmi8658_lire_temperature(Qmi8658 *e, int16_t *temperature_cdeg)
{
    if (e == NULL || temperature_cdeg == NULL || !e->initialise) { return false; }

    uint8_t t[2];
    lire_registres(e, REG_TEMP, t, 2u);
    int16_t brut = (int16_t)((uint16_t)t[0] | ((uint16_t)t[1] << 8));

    /* Fiche : la temperature est en 1/256 de degre Celsius.
       centidegres = brut x 100 / 256 = brut x 25 / 64, exact en entiers. */
    *temperature_cdeg = (int16_t)(((int32_t)brut * 25) / 64);
    return true;
}

/* ===========================================================================
 *  EF-103b — derive de l'horloge du capteur contre la PPS
 * ========================================================================= */

bool qmi8658_pps(Qmi8658 *e, uint64_t horodatage_pps_us)
{
    if (e == NULL || !e->initialise) { return false; }

    uint64_t ticks = lire_ticks(e);

    if (!e->pps_amorcee) {
        e->pps_amorcee   = true;
        e->pps_ticks_ref = ticks;
        e->pps_us_ref    = horodatage_pps_us;
        e->diag.nb_pps++;
        return true;
    }

    if (horodatage_pps_us <= e->pps_us_ref) {
        /* Temps qui recule : la base de temps a ete rechargee. On repart d'une
           reference propre plutot que de produire une derive absurde. */
        e->diag.nb_pps_rejetees++;
        e->pps_ticks_ref = ticks;
        e->pps_us_ref    = horodatage_pps_us;
        return false;
    }

    uint64_t d_us    = horodatage_pps_us - e->pps_us_ref;
    uint64_t d_ticks = ticks - e->pps_ticks_ref;

    /* Fenetre d'acceptation : une PPS manquee, un fix perdu ou un redemarrage
       produisent un intervalle aberrant. Une seule mesure fausse moyennee avec
       les bonnes suffirait a rendre la derive journalisee inexploitable. */
    if (d_us < 500000u || d_us > 60000000u || d_ticks == 0u) {
        e->diag.nb_pps_rejetees++;
        e->pps_ticks_ref = ticks;
        e->pps_us_ref    = horodatage_pps_us;
        return false;
    }

    /* Cadence mesuree, en ticks par seconde x 1000 (millitick/s) :
       d_ticks / (d_us / 1e6) x 1000 = d_ticks x 1e9 / d_us.
       En 64 bits : 240 000 ticks x 1e9 tient largement. */
    uint64_t cadence_milli = ((uint64_t)d_ticks * 1000000000ull) / d_us;
    e->diag.ticks_par_seconde_milli = (uint32_t)cadence_milli;

    if (e->diag.ticks_par_seconde_ref_milli == 0u) {
        if (e->cfg.ticks_par_seconde_nominal != 0u) {
            /* Reference de fiche : la derive mesuree est absolue. */
            e->diag.ticks_par_seconde_ref_milli =
                e->cfg.ticks_par_seconde_nominal * 1000u;
            e->diag.reference_mesuree = false;
        } else {
            /* ⚠️ Aucune valeur de fiche : la premiere mesure valable DEVIENT la
               reference, et le drapeau `reference_mesuree` dit au PC que la
               derive publiee est RELATIVE a cette premiere seconde disciplinee,
               pas absolue. Inventer une periode de tick nominale donnerait une
               derive chiffree et fausse. */
            e->diag.ticks_par_seconde_ref_milli = (uint32_t)cadence_milli;
            e->diag.reference_mesuree = true;
        }
    }

    int64_t ref  = (int64_t)e->diag.ticks_par_seconde_ref_milli;
    int64_t mes  = (int64_t)cadence_milli;
    e->diag.derive_ppm = (int32_t)(((mes - ref) * 1000000) / ref);
    e->diag.derive_valide = true;
    e->diag.nb_pps++;

    e->pps_ticks_ref = ticks;
    e->pps_us_ref    = horodatage_pps_us;
    return true;
}

bool qmi8658_derive(const Qmi8658 *e, int32_t *derive_ppm,
                    uint32_t *ticks_par_seconde_milli)
{
    if (e == NULL || !e->diag.derive_valide) { return false; }
    if (derive_ppm != NULL)             { *derive_ppm = e->diag.derive_ppm; }
    if (ticks_par_seconde_milli != NULL) {
        *ticks_par_seconde_milli = e->diag.ticks_par_seconde_milli;
    }
    return true;
}

const Qmi8658Diag *qmi8658_diag(const Qmi8658 *e)
{
    return (e != NULL) ? &e->diag : NULL;
}
