/* ===========================================================================
 *  AI_RC — journal de bord : l'ecriture du run sur la carte microSD
 *
 *  CDC rev. G : EF-201, EF-202, EF-204, EF-205, EF-206, EF-207, EF-208,
 *               EF-406, EF-409, ENF-102, ENF-106, ENF-306, ENF-308, EX-05.
 *
 *  ⚠️ TOUT CE FICHIER TOURNE SUR LE COEUR 0 — CDC ENF-102
 *    « Le contexte ① NE DOIT effectuer AUCUNE ecriture sur carte SD. »
 *    Une ecriture SD peut bloquer 40 ms ; sur le coeur 1, a 4 kHz, ce sont 160
 *    echantillons perdus. La regle n'est pas seulement documentee : chaque
 *    ecriture verifie sur quel coeur elle s'execute et REFUSE de s'executer
 *    ailleurs, en comptant le refus. Une regle qu'on ne peut pas violer par
 *    inadvertance vaut mieux qu'une regle qu'on relit.
 *
 *  CE QUE FAIT CE MODULE
 *    - ⚠️ IL NE MONTE PLUS LA CARTE (6 aout 2026, inventaire.md §8 Q4) : il
 *      CONSOMME un systeme de fichiers deja monte par principal.cpp, et exige
 *      qu'on lui declare l'etat de ce montage — voir `MontageCarte` plus bas.
 *      Il ecrit ensuite sur un bus PARTAGE avec la centrale inertielle.
 *    - cree un dossier par run, nomme depuis l'horodatage RTC
 *    - ecrit l'EN-TETE DE RUN complet en tete de fichier          (EF-205)
 *    - vide le tampon circulaire par blocs                        (EF-202)
 *    - produit une trame de BATTEMENT au moins a 1 Hz             (EF-207)
 *    - ecrit un PIED DE RUN a la fermeture                        (EF-208)
 *    - vide le tampon en urgence sur baisse de tension            (ENF-308)
 *    - detecte et ANNONCE : montage refuse, montage jamais tente, carte
 *      saturee, ecriture refusee — quatre situations, quatre codes, ⚠️ et
 *      surtout PAS un seul code pour deux causes (voir `DefautJournal`)
 *
 *  CE QU'IL NE FAIT PAS
 *    Aucune serialisation ecrite a la main : toute trame passe par
 *    airc_encoder_trame() de commun/. Aucune interpretation : le journal ecrit
 *    des grandeurs et des faits, jamais des conclusions (CDC EF-411).
 *
 *  ⚠️ CORRIGE LE 5 AOUT 2026 — SD_MMC (SDIO 4 bits) ETAIT FAUX, ET LE PREMIER
 *  ALLUMAGE REEL L'A MONTRE.
 *    Ce fichier employait SD_MMC sur des broches 47/48/33/21/14/39 qui
 *    n'etaient sourcees nulle part (« hypothese de brochage », jamais un
 *    releve). Le fil officiel LilyGO (depot Xinyuan-LilyGO/LilyGo-LoRa-Series,
 *    issue #140) etablit que la microSD du T-Beam Supreme est cablee en SPI :
 *    MOSI 35, SCK 36, MISO 37, CS 47. SD_MMC ne peut pas parler SPI ; le
 *    premier allumage l'a confirme en echouant sur A09.
 *
 *    ⚠️ ET LE POINT LE PLUS GRAVE : MOSI 35 / SCK 36 / MISO 37 SONT EXACTEMENT
 *    les broches du bus SPI de la centrale inertielle QMI8658 (voir
 *    principal.cpp §2, bus SPI n°2 : AIRC_BR_SPI2_SCK, AIRC_BR_SPI2_MISO,
 *    AIRC_BR_SPI2_MOSI, AIRC_BR_IMU_CS, AIRC_BR_SD_CS).
 *    ⚠️ NE PAS ecrire « AIRC_BR_SPI2_* » suivi d'une barre oblique ici : la
 *    sequence fermerait ce commentaire de bloc. Elle l'a fait une fois.
 *    Le bus est donc PHYSIQUEMENT PARTAGE entre la SD et l'IMU — seul le CS les
 *    distingue. L'audit de phase 0 avait pose
 *    ce risque en hypothese pour le bus radio/IMU (« si les bus sont partages,
 *    deux transactions s'entrelacent et les DEUX rendent des octets faux SANS
 *    AUCUN COMPTEUR ») ; il est ici CONFIRME pour SD/IMU. C'est pourquoi ce
 *    pilote ne touche JAMAIS le bus SPI sans passer par les deux rappels
 *    `ConfigJournal::prendre_bus` / `rendre_bus` — meme interface que
 *    `ParametresMaterielRadio` (radio.h), pour la meme raison : ce module ne
 *    connait ni les autres clients du bus ni leur priorite, il ne fait
 *    qu'appeler ce qu'on lui donne autour de chaque acces au support.
 *
 *    Toujours SdFat (greiman/SdFat, deja dans lib_deps — choisie pour ca) :
 *    l'exigence tenue est desormais « SPI, bus partage, verrouille », pas le
 *    nom d'une bibliotheque. Tout l'acces au support reste isole dans les
 *    memes methodes privees (EX-05) : changer de bus, c'est changer ces
 *    methodes et rien d'autre.
 * ========================================================================= */

#ifndef AIRC_VEHICULE_JOURNAL_H
#define AIRC_VEHICULE_JOURNAL_H

#include <stddef.h>
#include <stdint.h>

#include <SPI.h>
#include <SdFat.h>

#include "airc_trames.h"
#include "tampon.h"

namespace airc {

/* ---------------------------------------------------------------------------
 *  Modes de log — CDC EF-201 / EF-202
 * ------------------------------------------------------------------------- */
enum class ModeJournal : uint8_t {
    /* RAFALE — tout en PSRAM, ZERO ecriture SD pendant le run (EF-201).
     * Le fichier est cree, ecrit et ferme APRES le run. Le risque assume est
     * qu'une coupure d'alimentation en plein run perde tout : c'est
     * exactement le risque que couvre la vidange d'urgence ENF-308. */
    RAFALE = 0,
    /* CONTINU — le coeur 0 vide par blocs pendant le run (EF-202). */
    CONTINU = 1
};

enum class EtatJournal : uint8_t {
    INACTIF = 0,   /* jamais initialise */
    PRET,          /* carte montee, aucun run ouvert */
    RUN_OUVERT,
    DEFAUT         /* voir defaut() — toujours annonce */
};

/* Defauts. Chacun est ANNONCE (evenement + rappel) et jamais compense en
 * silence : CDC ENF-306, EF-406. */
enum class DefautJournal : uint8_t {
    AUCUN = 0,
    CONFIG_INVALIDE,
    PROTOCOLE_INATTENDU,   /* la taille d'une charge ne vaut pas ce qu'on croit */
    /* ⚠️ N'EST PLUS JAMAIS POSE DEPUIS LE 6 AOUT 2026, ET C'EST VOULU.
     * Ce module ne monte plus la carte (voir MontageCarte ci-dessous) : il ne
     * peut donc plus CONSTATER une absence physique, seulement rapporter ce
     * que le monteur lui declare. Un journal qui annoncerait « carte absente »
     * sans avoir parle a la carte fabriquerait un diagnostic. Le code est
     * conserve pour ne pas renumeroter les suivants, qui partent tels quels
     * dans les traces. */
    CARTE_ABSENTE,
    CARTE_ILLISIBLE,
    CARTE_SATUREE,
    DOSSIER_IMPOSSIBLE,
    FICHIER_IMPOSSIBLE,
    ECRITURE_ECHOUEE,
    TAMPON_DESYNCHRONISE,
    APPEL_HORS_COEUR_0,    /* ⚠️ violation de CDC ENF-102 */

    /* ⚠️ AJOUTES LE 6 AOUT 2026, EN FIN DE LISTE — ET LA POSITION EST UNE
     * EXIGENCE, PAS UN GOUT. Ces codes partent TELS QUELS dans
     * `AircEvenement.valeur_a` (poser_defaut) et s'impriment au demarrage
     * (« [boot] journal : REFUSE (defaut 5) »). Inserer une valeur au milieu
     * renumeroterait les onze autres et ferait mentir toutes les captures deja
     * prises. MONTAGE_REFUSE vaut donc 11, MONTAGE_NON_TENTE 12. */

    /* Le montage a ete TENTE par son proprietaire et il a ECHOUE. C'est le
     * code qui remplace le faux « defaut 5 » (CARTE_SATUREE) du premier
     * allumage : une carte qu'on n'a pas pu monter n'est pas une carte pleine,
     * et envoyer l'operateur faire de la place sur une carte vide est
     * exactement le defaut que ce projet combat. */
    MONTAGE_REFUSE = 11,

    /* PERSONNE n'a tente de monter la carte avant d'initialiser le journal.
     * Ce n'est pas un defaut du support : c'est un defaut de cablage entre
     * modules (le monteur unique n'a pas tourne, ou n'a pas declare son
     * resultat). Distinct de MONTAGE_REFUSE parce que l'action a mener n'est
     * pas la meme : ici on ne regarde pas la carte, on regarde le code. */
    MONTAGE_NON_TENTE = 12
};

/* ---------------------------------------------------------------------------
 *  ETAT DE MONTAGE DE LA CARTE — LE COEUR DU CORRECTIF DU 6 AOUT 2026
 *
 *  ⚠️ CE QUI S'EST PASSE, ET POURQUOI CE TYPE EXISTE.
 *  `Journal::monter_carte()` decidait « la carte est-elle deja montee ? » en
 *  testant `SdFs::card() != nullptr`. Ce test NE PEUT PAS repondre a cette
 *  question. Chaine etablie, source lue (SdFat 2.3.1, deja dans lib_deps) :
 *      SdCardFactory::newCard(SdSpiConfig)  ->  `m_spiCard.begin(config);
 *                                                return &m_spiCard;`
 *      — l'adresse est rendue INCONDITIONNELLEMENT, meme quand l'init echoue ;
 *      SdBase::cardBegin()  ->  `m_card = m_cardFactory.newCard(cfg);`
 *      — donc `m_card` est non nul des qu'un begin() a ete TENTE ;
 *      SdBase::begin()      ->  `cardBegin(cfg) && volumeBegin()`.
 *  Apres un begin() rate, `card()` est donc NON NUL. Le journal en concluait
 *  « deja montee », sautait le montage, puis `relever_espace_libre()` lisait
 *  0 octet libre sur un volume non monte (`FsVolume::freeClusterCount()` rend
 *  0 quand aucun volume n'est ouvert), et 0 <= marge de 8 Mo donnait
 *  CARTE_SATUREE. Le premier allumage a imprime « [boot] journal : REFUSE
 *  (defaut 5) » : le journal annoncait UNE CARTE PLEINE SUR UNE CARTE ABSENTE.
 *
 *  UN POINTEUR NE PORTE QUE DEUX VALEURS ; IL Y A TROIS SITUATIONS.
 *  Elles n'appellent ni le meme diagnostic, ni le meme geste :
 *      JAMAIS_TENTE — personne n'a monte : on regarde le code, pas la carte
 *      REFUSE       — monte et refuse : on regarde la carte et le cablage
 *      MONTEE       — montee et exploitable : on peut ecrire
 *  Seul CELUI QUI MONTE connait la difference entre les deux premieres. Elle
 *  ne se devine pas depuis l'objet : elle se DECLARE.
 *
 *  ⚠️ ET CE N'EST PAS QU'UNE QUESTION DE MESSAGE. Le meme garde decidait aussi
 *  s'il fallait monter. Le corriger a moitie — dire la verite mais continuer a
 *  ecrire — ferait emettre des transactions SPI en croyant la carte montee,
 *  SUR LE BUS PARTAGE AVEC LA CENTRALE INERTIELLE (voir l'en-tete de ce
 *  fichier) : un faux diagnostic deviendrait une corruption de bus silencieuse.
 *  D'ou la regle ci-dessous, indissociable de ce type.
 *
 *  REGLE — UN SEUL MONTEUR DANS TOUT LE FIRMWARE (inventaire.md §8, Q4)
 *  `principal.cpp` monte ; ce module CONSOMME un objet deja monte et n'appelle
 *  JAMAIS `SdFs::begin()`. `Journal::monter_carte()` a ete SUPPRIMEE, pas
 *  corrigee. Effet de bord voulu : la seconde configuration SdFat du firmware
 *  disparait avec elle. Elle valait `SHARED_SPI` SEUL, sans `USER_SPI_BEGIN`,
 *  la ou principal.cpp monte en `SHARED_SPI | USER_SPI_BEGIN` ; sans cette
 *  option, SdFat rappelle `SPIClass::begin()` SANS ARGUMENTS et reconfigure le
 *  bus sur ses broches par defaut — c'est-a-dire sous la centrale inertielle.
 *  Ce chemin n'etait inatteignable qu'a cause du faux diagnostic ci-dessus :
 *  corriger le diagnostic sans supprimer le monteur ouvrait la trappe.
 * ------------------------------------------------------------------------- */
enum class MontageCarte : uint8_t {
    JAMAIS_TENTE = 0,
    REFUSE       = 1,
    MONTEE       = 2
};

/* ---------------------------------------------------------------------------
 *  CE QUE LE JOURNAL ATTEND DE SON APPELANT — interface a cabler dans
 *  `principal.cpp` (lot V, jeton principal.cpp)
 *
 *  `systeme_de_fichiers` : l'objet SdFs de l'appelant, celui-la meme sur
 *  lequel il a lu la configuration et le terrain (principal.cpp §10). Le
 *  journal n'en prend pas la propriete et ne le monte pas.
 *  `montage` : ce que le monteur A REELLEMENT CONSTATE, pas ce qu'on suppose.
 *
 *  Cablage attendu, mot pour mot, dans principal.cpp §7 :
 *      airc::CarteJournal cj_carte;
 *      cj_carte.systeme_de_fichiers = &s_carte_sd;
 *      cj_carte.montage = s_sd_montee  ? airc::MontageCarte::MONTEE
 *                       : s_sd_tentee  ? airc::MontageCarte::REFUSE
 *                                      : airc::MontageCarte::JAMAIS_TENTE;
 *      s_journal.initialiser(s_tampon, s_sequenceur, s_compteurs,
 *                            cj_carte, cj, annonce_journal, NULL);
 *  ⚠️ `s_sd_tentee` N'EXISTE PAS ENCORE dans principal.cpp : il n'y a que
 *  `s_sd_montee`. C'est UN drapeau a poser en tete de `sd_monter()`, avant le
 *  `begin()` — pas apres, sinon un montage qui n'a jamais tourne et un montage
 *  refuse redeviennent indiscernables, ce qui est precisement le defaut qu'on
 *  vient de fermer.
 * ------------------------------------------------------------------------- */
struct CarteJournal {
    SdFs*        systeme_de_fichiers;
    MontageCarte montage;
};

/* Deduction de l'etat de montage depuis l'objet SdFat seul — voir la surcharge
 * de transition de `Journal::initialiser`. Exposee ici pour etre EXERCEE par
 * un banc : une deduction qu'aucun test ne regarde est une hypothese.
 * ⚠️ Ne touche pas le bus SPI : `fatType()` et `card()` ne lisent que des
 * pointeurs deja en memoire (SdFat 2.3.1, FsVolume.h:154 et SdFat.h:401). */
MontageCarte montage_deduit(SdFs& carte);

/* ---------------------------------------------------------------------------
 *  Horodatage RTC — CDC EF-205
 *
 *  Fourni par l'appelant (PCF8563 sur Wire1, adresse 0x51). Le journal ne
 *  parle a aucun capteur : il recoit une date, ou l'absence de date.
 *  ⚠️ `valide` a false n'est PAS une erreur : c'est un mode degrade EXPLICITE.
 *  Le dossier prend alors un nom sans date, et l'operateur le voit.
 * ------------------------------------------------------------------------- */
struct HorodatageRtc {
    uint16_t annee;
    uint8_t  mois;
    uint8_t  jour;
    uint8_t  heure;
    uint8_t  minute;
    uint8_t  seconde;
    bool     valide;
};

/* ---------------------------------------------------------------------------
 *  Configuration — CDC EX-11 : aucune valeur en dur qui devrait etre reglable
 * ------------------------------------------------------------------------- */

/* Taille de bloc par defaut : 32 ko + 512 o.
 *
 *  EF-202 exige des blocs >= 32 ko. Le tampon rend des blocs decoupes sur des
 *  FRONTIERES DE TRAME : un bloc peut donc etre plus court que la taille
 *  demandee, d'au plus une trame maximale (263 o). En demandant 33 280 o on
 *  garantit 33 280 - 263 = 33 017 o, soit toujours plus de 32 ko.
 *  ⚠️ Seule exception, une fois par tour de tampon : le bloc qui bute sur la
 *  fin physique du tampon circulaire est plus court. C'est une propriete du
 *  tampon, elle est comptee, elle n'est pas cachee. */
static constexpr uint32_t JOURNAL_TAILLE_BLOC_DEFAUT_O = 32u * 1024u + 512u;

/* Periode de battement par defaut : 1 s — EF-207 exige « au moins 1 Hz ». */
static constexpr uint32_t JOURNAL_PERIODE_BATTEMENT_DEFAUT_US = 1000000u;

/* Marge de carte par defaut : 8 Mo. En dessous, on declare la carte saturee et
 * on ferme proprement. Ecrire jusqu'a l'octet libre produit un fichier tronque
 * sans pied de run, donc un run qu'on ne peut plus distinguer d'une coupure
 * d'alimentation — on perd l'information la plus utile du log. */
static constexpr uint32_t JOURNAL_MARGE_CARTE_DEFAUT_O = 8u * 1024u * 1024u;

/* Nombre maximal de battements differes conserves en mode RAFALE.
 * 256 battements a 1 Hz = 256 s, contre 128 s de donnees que le tampon peut
 * porter au debit nominal : la reserve couvre le pire cas avec un facteur 2. */
static constexpr uint16_t JOURNAL_BATTEMENTS_DIFFERES_MAX = 256u;

/* Nombre maximal de blocs vides par appel a servir(). Borne le temps passe
 * dans le journal pour que la radio, l'OLED et la voie montante gardent la
 * main sur le coeur 0 : 4 blocs = ~130 ko = ~4 s de donnees au debit nominal,
 * de quoi rattraper un a-coup d'ecriture sans monopoliser le coeur. */
static constexpr uint32_t JOURNAL_BLOCS_MAX_PAR_SERVICE = 4u;

/* ⚠️ Taille de tranche d'ecriture SD — CDC ENF-102, principal.cpp §5 R2.
 * Le bus SPI de la SD est PARTAGE avec le QMI8658 (journal.h, en tete). R2
 * impose : « le coeur 0 ne retient jamais le bus plus de
 * AIRC_SPI_DETENTION_MAX_US [8 ms] [...] le journal doit decouper ses
 * ecritures et RENDRE le bus entre deux tranches ». Une ecriture de bloc
 * (32,5 ko, JOURNAL_TAILLE_BLOC_DEFAUT_O) en UNE SEULE transaction SPI
 * retiendrait le bus largement au-dela de ce plafond — la mesure faite sous
 * SDIO donnait deja jusqu'a 40 ms pour un bloc comparable. 512 o = un secteur
 * SD, la plus petite unite d'ecriture qui ait un sens physique : c'est la
 * granularite la plus fine que l'API de fichier offre pour rendre le bus
 * entre deux tranches. Chaque tranche prend et rend le verrou separement
 * (voir Journal::ecrire_octets) ; tout depassement du plafond reste MESURE et
 * COMPTE par `prendre_bus`/`rendre_bus` cote appelant, jamais suppose ici. */
static constexpr uint32_t JOURNAL_SD_TRANCHE_O = 512u;

/* Emplacements sur la carte. La chaine PC lit `runs/<run>/vehicule.bin`
 * (cf. pc/rapport.py) : ce nommage est une interface, pas un detail. */
static constexpr const char* JOURNAL_RACINE_RUNS = "/runs";
static constexpr const char* JOURNAL_NOM_FICHIER = "vehicule.bin";

/* Taille de la charge d'une trame de battement, deduite champ par champ de
 * AircBattement (airc_trames.h) :
 *   horodatage_us 8 + 5 compteurs x 4 + drapeaux 2 + etat 1 + charge_cpu 1 */
static constexpr uint32_t JOURNAL_CHARGE_BATTEMENT_O = 8u + (5u * 4u) + 2u + 1u + 1u;
static constexpr uint32_t JOURNAL_TRAME_BATTEMENT_O =
    (uint32_t)AIRC_ENTETE_TAILLE + JOURNAL_CHARGE_BATTEMENT_O + (uint32_t)AIRC_CRC_TAILLE;

struct ConfigJournal {
    ModeJournal mode;
    uint32_t taille_bloc_o;            /* EF-202 */
    uint32_t periode_battement_us;     /* EF-207 */
    uint32_t marge_carte_min_o;

    /* ⚠️ ESPACE LIBRE RAPIDE — sans ce rappel, le journal paie 17 SECONDES.
     *
     * `SdFat::freeClusterCount()` parcourt toute la table d'allocation, et il
     * RETIENT LE BUS PARTAGE pendant tout le parcours. Mesure du 2 septembre
     * 2026 sur une carte FAT32 de 29 Go :
     *     [boot] journal : releve d'espace libre = 17 309 313 us
     *     [spi2] detention_max = 17 309 307 us (plafond 8000)
     * Les deux se recouvrent a six microsecondes pres : toute la detention
     * venait de la. Le montage, lui, ne pese que 23 ms.
     *
     * FAT32 range pourtant un compte de clusters libres dans son secteur
     * FSInfo — UNE lecture de 512 octets au lieu d'un parcours complet. Ce
     * rappel permet a l'appelant de le fournir, parce que lui seul connait le
     * secteur de depart de la partition (ici : un volume GPT monte par offset).
     *
     * Rend `true` et renseigne `octets` si la valeur est exploitable ; rend
     * `false` si elle ne l'est pas — auquel cas l'espace libre est declare
     * INCONNU, et surtout pas zero : c'est ce zero-la qui avait produit le faux
     * « carte saturee » du defaut M1.
     *
     * NULL : le journal retombe sur le parcours complet, avec son cout. */
    bool (*espace_libre_rapide)(void *ctx, uint64_t *octets);
    void *ctx_espace_libre;
    uint16_t nb_battements_differes_max;

    /* --- vidange d'urgence, CDC ENF-308 --- */
    uint16_t tension_vidange_mv;       /* seuil de baisse de tension */
    uint8_t  confirmations_tension;    /* EF-409 : N mesures consecutives */

    /* --- alerte de saturation du tampon, CDC EF-406 + EF-409 --- */
    uint8_t  seuil_tampon_pct;         /* leve l'alerte au-dessus */
    uint8_t  hysteresis_tampon_pct;    /* la retire en dessous de seuil - h */

    /* --- bus SPI, PARTAGE avec le QMI8658 ---
     * Source du brochage : fil officiel LilyGO, depot
     * Xinyuan-LilyGO/LilyGo-LoRa-Series, issue #140 — MOSI 35, SCK 36,
     * MISO 37, CS 47. Aucune valeur par defaut : une broche fausse ne se
     * detecte pas a la lecture du code, elle se detecte a l'absence de carte
     * (A09). Elles viennent de la configuration (EX-11) et sont journalisees.
     *
     * `bus_spi` DOIT etre le MEME objet SPIClass que celui de l'IMU
     * (principal.cpp : le bus SPI n°2, deja demarre avec les broches
     * ci-dessus) : MOSI/SCK/MISO sont physiquement les memes broches, seul le
     * CS change. Le journal n'appelle donc JAMAIS `bus_spi->begin()` — il
     * suppose le bus deja ouvert par son proprietaire, exactement comme
     * `ParametresMaterielRadio::demarrer_bus == false` (radio.h). */
    SPIClass* bus_spi;
    int8_t    broche_cs;
    /* Vitesse SCK en Hz. ⚠️ CE QUI BORNE LA SECURITE ICI N'EST PLUS LA
     * FREQUENCE, C'EST LA DUREE DE DETENTION DU BUS. 40 MHz etait la cadence
     * SDIO 4 bits ; sans objet des qu'on est en SPI. Sur le bus REELLEMENT
     * PARTAGE avec le QMI8658, le risque materiel (voir plus haut) est
     * l'ENTRELACEMENT de deux transactions, pas la marge de signal d'une
     * horloge trop rapide — et ce risque est ferme par `prendre_bus`/
     * `rendre_bus` ci-dessous, pas par cette frequence. La valeur qui a une
     * justification EMPIRIQUE sur ce cablage precis est celle du QMI8658
     * (10 MHz) : le premier allumage reel du 5 aout 2026 l'a mesuree fiable
     * sur EXACTEMENT ces pistes (materiel-verifie.md). L'assortir a la carte
     * plutot que de choisir une valeur non mesuree est le choix retenu par
     * l'integration (principal.cpp, AIRC_SD_SPI_HZ) ; ce module n'impose rien
     * ici et n'a pas de valeur par defaut. */
    uint32_t  frequence_hz;

    /* --- verrou d'exclusion mutuelle du bus SPI partage ---
     * Meme contrat que ParametresMaterielRadio::prendre_bus/rendre_bus
     * (radio.h) : deux fonctions sans etat, appelees respectivement AVANT et
     * APRES chaque acces au support (monter, creer un dossier,
     * ouvrir/ecrire/fermer un fichier, relever l'espace libre). NULL est une
     * valeur LEGITIME seulement pour un bus reellement dedie — ce qui n'est
     * PAS le cas ici (voir l'avertissement en tete de fichier) : sans ces deux
     * rappels cables, la carte SD et la centrale inertielle se corrompraient
     * mutuellement, en silence. L'implementation vit dans principal.cpp (lot
     * brochage-verrou) : ce module ne fait qu'appeler ce qu'on lui donne. */
    void (*prendre_bus)(void);
    void (*rendre_bus)(void);
};

/* ---------------------------------------------------------------------------
 *  Annonce — CDC ENF-306
 *
 *  Tout defaut est publie ici en plus d'etre journalise : c'est ce qui permet
 *  a la radio, a l'OLED et au dashboard de le voir. Un pointeur de fonction et
 *  non un std::function : ce dernier alloue (CDC ENF-101).
 * ------------------------------------------------------------------------- */
using RappelAnnonce = void (*)(const AircEvenement& evenement, void* contexte);

/* ---------------------------------------------------------------------------
 *  Progression — CDC ENF-104, ENF-308, EF-208 (defaut D7)
 *
 *  ⚠️ POURQUOI CE RAPPEL EXISTE.
 *  `fermer_run` et `vidange_urgence` ne sont pas des operations courtes : elles
 *  enchainent la vidange COMPLETE du tampon, soit jusqu'a 128 ecritures de bloc
 *  de 32,5 ko a la suite. Une ecriture SD bloque 5 a 40 ms ; au-dela de 62 ms
 *  de moyenne, le chien de garde de 8 s de la tache appelante expire et
 *  `panic = true` redemarre la carte AU MILIEU DE LA FERMETURE — c'est-a-dire
 *  qu'il coupe precisement l'operation qui sauve la fin du run. Le fichier
 *  reste alors sans pied et le PC conclut « coupure d'alimentation » : vrai en
 *  apparence, faux en cause.
 *
 *  Le journal ne connait pas le chien de garde, et il n'a pas a le connaitre :
 *  il SIGNALE sa progression, un pas a la fois, et l'appelant decide ce qu'il
 *  en fait. Ce rappel est appele APRES chaque bloc ecrit et autour de chaque
 *  operation de fichier longue ; il DOIT etre bref et ne rien bloquer.
 *
 *  ⚠️ Il est appele depuis la tache qui appelle le journal — et cette tache est
 *  `airc_log`, et elle seule (voir « MONO TACHE » plus bas). C'est ce qui rend
 *  `esp_task_wdt_reset()` licite dedans : il rearme le chien de garde de la
 *  tache reellement occupee, pas celui d'une autre.
 *
 *  Pointeur de fonction, jamais std::function : ce dernier alloue (ENF-101). */
using RappelProgression = void (*)(void* contexte);

struct StatsJournal {
    /* Trames produites PAR LE JOURNAL (en-tete, battements, evenements, pied).
     * Les trames venant du tampon sont comptees par le tampon lui-meme ; le
     * pied de run publie la somme des deux. */
    uint32_t nb_trames_ecrites;
    uint64_t nb_octets_ecrits;
    uint32_t nb_blocs_ecrits;
    uint32_t nb_battements_produits;
    uint32_t nb_battements_differes_perdus;
    uint32_t nb_echecs_ecriture;
    uint32_t nb_octets_perdus_ecriture;
    uint32_t duree_max_ecriture_us;      /* ⚠️ mesure du blocage SD reel */
    uint32_t nb_appels_hors_coeur_0;     /* CDC ENF-102 : doit rester a 0 */
    uint32_t nb_vidanges_urgence;
    uint64_t octets_libres_estimes;
    /* Duree du dernier releve d'espace libre, en microsecondes. Publiee parce
       que ce parcours de table d'allocation RETIENT LE BUS PARTAGE : sans le
       chiffre, « detention_max = 17,25 s » n'accuse personne en particulier. */
    uint32_t duree_releve_espace_us;
    /* Faux si l'espace libre n'a pas pu etre etabli. ⚠️ A NE PAS CONFONDRE
       AVEC ZERO : « inconnu » et « plein » sont deux choses opposees, et les
       confondre a deja produit un faux « carte saturee » (defaut M1). */
    bool     espace_libre_connu;
    /* ⚠️ L'appelant a declare la carte MONTEE et le volume n'etait pas ouvert.
     * DOIT rester a 0. Une valeur non nulle signale que deux modules ne
     * s'accordent pas sur l'etat du support — c'est-a-dire exactement la
     * situation dans laquelle une valeur fausse passe pour juste. */
    uint32_t nb_declarations_montage_contredites;
};

/* ===========================================================================
 *  Journal
 *
 *  ⚠️⚠️ MONO TACHE — CE N'EST PAS UN VOEU, C'EST UN PREREQUIS ⚠️⚠️
 *
 *  TOUTE methode publique de cette classe s'appelle depuis UNE SEULE tache :
 *  `airc_log` (coeur 0, priorite 8). Aucune exception, y compris pour les
 *  lectures (`lire_stats`, `etat`, `defaut`) : elles ne prennent aucun verrou
 *  et rendraient un instantane dechire.
 *
 *  Cette classe ne porte AUCUN verrou interne, et c'est deliberé : un verrou
 *  ici serait pris pendant les 5 a 40 ms d'une ecriture SD, par une tache de
 *  priorite 5 qui attendrait une tache de priorite 8. Le prix de la
 *  correction serait une inversion de priorite dans le chemin de l'energie
 *  (ENF-308), c'est-a-dire dans le chemin qui sauve la fin du run.
 *
 *  CE QUE COUTE LA VIOLATION DE CETTE REGLE — mesure, pas suppose :
 *    - `tampon_trame_` est un membre unique : une seconde tache le reecrit
 *      pendant que la premiere bloque, et LE PIED DE RUN est remplace par un
 *      battement. Le PC lit alors un run ferme proprement comme une COUPURE
 *      D'ALIMENTATION, et desactive tous les controles EF-207 (EF-208).
 *    - `Tampon::reserver_bloc` refuse quand un bloc est deja en vol et rend 0 ;
 *      `vider` s'arrete a la premiere reservation nulle. La VIDANGE FINALE du
 *      run ecrit alors ZERO octet — jusqu'a ~4 s de fin de run disparaissent —
 *      pendant que le pied, lui, est ecrit et declare la fin normale (EF-202).
 *    - deux consommateurs simultanes du tampon peuvent obtenir le meme bloc et
 *      injecter des echantillons DUPLIQUES, horodates et sequences valides,
 *      dans les integrations de vitesse et de distance (EF-206).
 *  Les trois sont SILENCIEUX. Le log reste lisible et parait integre.
 *
 *  COMMENT LE SUPERVISEUR PARLE AU JOURNAL.
 *  `airc_sup` (priorite 5) a besoin d'ouvrir, de fermer, de pousser la tension
 *  et la supervision. Il ne le fait JAMAIS en appelant ces methodes : il depose
 *  une `DemandeJournal` dans une file FreeRTOS que `airc_log` vide en tete de
 *  boucle (voir `principal.cpp` §17). En retour, `airc_log` publie un
 *  instantane de l'etat sous section critique, et `airc_sup` lit CET
 *  instantane. C'est la meme discipline que celle deja retenue pour la radio.
 * ========================================================================= */
class Journal {
public:
    Journal() = default;
    Journal(const Journal&) = delete;
    Journal& operator=(const Journal&) = delete;

    /* --- initialisation, coeur 0 -----------------------------------------
     *
     * ⚠️ NE MONTE RIEN (voir MontageCarte plus haut, et inventaire.md §8 Q4).
     * Le journal CONSOMME une carte que son proprietaire a deja montee, et il
     * exige qu'on lui DISE ce que ce montage a donne. Il verifie ensuite que
     * le volume est bien ouvert et qu'il y reste de la place.
     *
     * CE QUE REND `defaut()` QUAND CETTE FONCTION REND false — chaque cas est
     * un diagnostic DIFFERENT, et c'est tout l'objet du correctif :
     *   MONTAGE_NON_TENTE (12) `montage` vaut JAMAIS_TENTE : le monteur unique
     *                          n'a pas tourne, ou n'a pas declare son resultat
     *   MONTAGE_REFUSE    (11) `montage` vaut REFUSE : le support a ete tente
     *                          et refuse — ou bien MONTEE a ete declare alors
     *                          que le volume n'est pas ouvert (contradiction,
     *                          voir plus bas)
     *   CARTE_SATUREE     (5)  volume ouvert, et il y reste moins que
     *                          `marge_carte_min_o` — ⚠️ CE CODE N'EST DESORMAIS
     *                          ATTEIGNABLE QUE SUR UNE CARTE REELLEMENT MONTEE
     *   CONFIG_INVALIDE   (1)  configuration ou tampon inexploitables
     *   PROTOCOLE_INATTENDU(2) la charge de battement ne fait plus 32 o
     *
     * ⚠️ LA DECLARATION EST CRUE, MAIS ELLE EST CORROBOREE. Si l'appelant
     * declare MONTEE alors que `SdFs::fatType()` rend 0 — aucun volume ouvert —
     * le journal REFUSE de demarrer (MONTAGE_REFUSE) au lieu de le croire.
     * Ecrire sur la foi d'une declaration fausse ferait emettre du SPI sur le
     * bus partage avec la centrale inertielle. `fatType()` ne touche pas le
     * bus : il ne lit que deux pointeurs deja en memoire (FsVolume::fatType).
     *
     * Verifie egalement que la taille de charge du battement vaut bien ce que
     * ce fichier suppose : si le protocole evoluait sans que ce module suive,
     * on refuserait de demarrer plutot que d'ecrire des battements mal
     * dimensionnes. */
    bool initialiser(Tampon& tampon,
                     SequenceurTrames& sequenceur,
                     const CompteursSources& compteurs,
                     const CarteJournal& carte,
                     const ConfigJournal& config,
                     RappelAnnonce rappel,
                     void* contexte_rappel);

    /* --- ⚠️ SURCHARGE DE TRANSITION — A SUPPRIMER PAR LE LOT V -------------
     *
     * Meme fonction, mais SANS declaration de montage : elle DEDUIT l'etat de
     * l'objet SdFs lui-meme. Elle existe pour une seule raison : `journal.cpp`
     * et `principal.cpp` sont sous deux jetons de lot differents et sont
     * modifies en parallele ; sans elle, ce correctif casserait la compilation
     * du firmware au lieu de la laisser verte.
     *
     * CE QU'ELLE DEDUIT, ET CE QU'ELLE VAUT :
     *   fatType() != 0                    -> MONTEE       (fait, pas supposition)
     *   fatType() == 0 && card() != NULL  -> REFUSE       (voir ci-dessous)
     *   fatType() == 0 && card() == NULL  -> JAMAIS_TENTE
     * La deuxieme ligne s'appuie sur la chaine SdFat citee plus haut :
     * `m_card` naît a nullptr et ne devient non nul que dans `cardBegin()`,
     * c'est-a-dire uniquement si un `begin()` a ete TENTE. Ce qui rendait
     * l'ancien garde menteur est exactement ce qui rend cette deduction
     * informative — mais elle reste une deduction : elle depend d'un detail
     * d'implementation d'une bibliotheque tierce, la declaration non. C'est
     * pourquoi la surcharge ci-dessus est la bonne, et celle-ci provisoire. */
    bool initialiser(Tampon& tampon,
                     SequenceurTrames& sequenceur,
                     const CompteursSources& compteurs,
                     SdFs& carte,
                     const ConfigJournal& config,
                     RappelAnnonce rappel,
                     void* contexte_rappel);

    /* --- origine de la base de temps des champs `t0_us` — CDC ENF-106 -----
     *
     * ⚠️ A appeler AVANT ouvrir_run, et avec la MEME origine que celle employee
     * par l'acquisition pour encoder ses trames. Le tampon circulaire porte, au
     * moment ou le run s'ouvre, les >= 10 s ANTERIEURES (pre-declenchement,
     * EF-203) : ces trames ont ete datees avant que le run n'existe. Sans cette
     * declaration, le journal daterait SES trames depuis l'ouverture du run, et
     * un meme fichier porterait deux origines de temps sans que rien ne le
     * dise. Sans appel, l'origine reste l'instant d'ouverture (comportement
     * historique, correct quand il n'y a pas de pre-declenchement). */
    void definir_origine_t0(uint64_t origine_us);

    /* --- progression, CDC ENF-104 (defaut D7) ----------------------------
     * Voir RappelProgression ci-dessus. Sans appel, le journal ne signale
     * rien et se comporte comme avant : c'est un ajout, pas une dependance. */
    void definir_rappel_progression(RappelProgression rappel, void* contexte);

    /* --- cycle de vie d'un run — CDC EF-204 ------------------------------
     *
     * `entete` est fourni COMPLET par l'appelant (EF-205) : le journal ne
     * connait ni les capteurs, ni la configuration, ni le terrain. Il en
     * complete uniquement le mode de log, qu'il est seul a connaitre.
     *
     * `incert` — CDC EF-613 — porte l'incertitude RELATIVE (pour mille) des
     * trois grandeurs A_MESURER de `entete` (masse_g, diametre_pneu_um,
     * rapport_final_x1000), telle que lue dans la section [incertitudes] du
     * .cfg (config.h). Ecrite dans une trame AIRC_T_INCERT juste apres
     * AIRC_T_HDR (ecrire_entete()) : type A PART, jamais un champ de plus
     * dans AircEnteteRun (regle d'evolution du protocole, airc_trames.h).
     *
     * Libere la retention de pre-declenchement : les >= 10 s anterieures
     * deviennent consommables et partiront dans le fichier de run (EF-203). */
    bool ouvrir_run(const AircEnteteRun& entete,
                    const AircIncert& incert,
                    const HorodatageRtc& horodatage,
                    uint64_t maintenant_us);

    /* A appeler regulierement depuis la boucle du coeur 0. Vide le tampon,
     * produit les battements, surveille la saturation. Rend false si un defaut
     * est actif. */
    bool servir(uint64_t maintenant_us);

    /* Ferme le run : vidange complete, battements differes, PIED DE RUN.
     * `fin_normale` a false marque un run interrompu autrement que par la
     * detection de fin (EF-208). ⚠️ Une coupure d'alimentation ne passe par
     * aucune de ces deux valeurs : elle laisse le fichier SANS pied, et c'est
     * precisement ainsi qu'on la reconnait. */
    bool fermer_run(uint64_t maintenant_us, bool fin_normale);

    /* --- ENF-308 — vidange d'urgence sur baisse de tension ----------------
     *
     * A appeler a chaque mesure de tension (>= 1 Hz, EF-109). Sous le seuil
     * pendant N mesures consecutives (EF-409), declenche la vidange complete
     * et la fermeture du run. Rend true si la vidange a ete declenchee. */
    bool surveiller_tension(uint64_t maintenant_us, uint16_t tension_mv);

    /* Vidange immediate, sans attendre la confirmation. Utilisable sur ordre
     * du superviseur. */
    bool vidange_urgence(uint64_t maintenant_us, uint16_t tension_mv);

    /* --- supervision -----------------------------------------------------
     *
     * Valeurs que le journal ne peut pas connaitre seul et qui partent dans
     * chaque battement (EF-207) : elles sont poussees par le superviseur. */
    void mettre_a_jour_supervision(uint16_t drapeaux_qualite,
                                   uint8_t etat_systeme,
                                   uint8_t charge_cpu_pct);

    EtatJournal   etat() const { return etat_; }
    DefautJournal defaut() const { return defaut_; }
    /* Ce que le journal a RETENU du montage — declare par l'appelant, ou
     * deduit par la surcharge de transition, puis corrobore. C'est cette
     * valeur, et non `defaut()`, qui dit a l'operateur ou regarder. */
    MontageCarte  montage_carte() const { return montage_; }
    bool          run_ouvert() const { return etat_ == EtatJournal::RUN_OUVERT; }
    const char*   chemin_run() const { return chemin_dossier_; }
    void          lire_stats(StatsJournal& sortie) const;

private:
    /* --- acces au support, SPI partage — EX-05 ----------------------------
     * Les seules methodes qui parlent au materiel de stockage. Chacune prend
     * `config_.prendre_bus`/`rendre_bus` AUTOUR de son acces SdFat (voir
     * l'avertissement en tete de fichier) : c'est ici, et nulle part ailleurs,
     * que le bus partage avec le QMI8658 est en jeu.
     * ⚠️ `monter_carte()` A ETE SUPPRIMEE LE 6 AOUT 2026 : ce module ne monte
     * plus (Q4), et avec elle disparait la seconde configuration SdFat du
     * firmware — voir MontageCarte dans journal.h. */

    /* Le support est-il utilisable a cet instant ? Garde-fou de dernier
     * recours : aucune des methodes ci-dessous ne doit pouvoir emettre une
     * transaction SPI sur un volume qui n'est pas ouvert. L'etat du journal
     * l'interdit deja ; ceci le rend impossible. */
    bool support_disponible() const;
    bool creer_dossier_run();
    bool ouvrir_fichier();
    /* Cree dossier, fichier et en-tete si ce n'est pas deja fait. En CONTINU
     * c'est fait a l'ouverture du run ; en RAFALE c'est fait a la fermeture,
     * ou a la vidange d'urgence — jamais pendant le run (EF-201). */
    bool preparer_fichier();
    bool ecrire_octets(const uint8_t* octets, uint32_t taille_o);
    void fermer_fichier();
    void relever_espace_libre();

    /* --- trames ---------------------------------------------------------- */
    bool ecrire_trame(const AircTrame& trame);
    bool ecrire_entete();
    bool ecrire_pied(uint64_t maintenant_us, bool fin_normale);
    bool produire_battement(uint64_t maintenant_us);
    bool ecrire_battements_differes();

    /* --- vidange --------------------------------------------------------- */
    uint32_t vider(uint32_t nb_blocs_max, bool exiger_bloc_plein);

    /* --- progression ------------------------------------------------------
     * Un pas vient d'etre franchi dans une operation longue. Rien de plus. */
    void respirer();

    /* --- annonce --------------------------------------------------------- */
    void annoncer(uint8_t type_evenement, uint8_t gravite,
                  int32_t valeur_a, int32_t valeur_b, int32_t seuil,
                  uint64_t maintenant_us);
    void poser_defaut(DefautJournal defaut, uint64_t maintenant_us);

    /* --- noms ------------------------------------------------------------ */
    void composer_nom_dossier(uint32_t suffixe);

    uint32_t t0_relatif_us(uint64_t maintenant_us) const;

    Tampon*                 tampon_ = nullptr;
    SequenceurTrames*       sequenceur_ = nullptr;
    const CompteursSources* compteurs_ = nullptr;
    SdFs*                   carte_ = nullptr;   /* propriete de l'appelant */
    ConfigJournal           config_{};
    RappelAnnonce           rappel_ = nullptr;
    void*                   contexte_rappel_ = nullptr;
    RappelProgression       progression_ = nullptr;
    void*                   contexte_progression_ = nullptr;

    EtatJournal   etat_ = EtatJournal::INACTIF;
    DefautJournal defaut_ = DefautJournal::AUCUN;
    /* ⚠️ L'ETAT EXPLICITE QUI REMPLACE `carte_->card() != nullptr`. Tant qu'il
     * ne vaut pas MONTEE, `carte_` est nullptr et aucune methode d'acces au
     * support ne peut rien emettre. */
    MontageCarte  montage_ = MontageCarte::JAMAIS_TENTE;

    FsFile   fichier_;
    char     chemin_dossier_[64] = {0};
    char     chemin_fichier_[80] = {0};

    AircEnteteRun entete_{};
    AircIncert    incert_{};   /* CDC EF-613 — voir ouvrir_run() */
    HorodatageRtc horodatage_run_{};
    uint64_t t0_run_us_ = 0;
    uint64_t origine_t0_us_ = 0;
    bool     origine_t0_definie_ = false;
    uint64_t prochain_battement_us_ = 0;
    uint8_t  confirmations_tension_ = 0;
    bool     vidange_faite_ = false;
    bool     dans_annonce_ = false;
    bool     alerte_tampon_active_ = false;
    bool     entete_ecrite_ = false;

    uint16_t drapeaux_qualite_ = AIRC_Q_OK;
    uint8_t  etat_systeme_ = 0;
    uint8_t  charge_cpu_pct_ = 0;

    uint64_t octets_libres_ = 0;

    /* Tampon d'encodage d'une trame. Membre et non pile : le journal est mono
     * tache par construction (voir « MONO TACHE » en tete de la classe), et une
     * allocation de pile de 263 o par appel dans une tache dimensionnee au plus
     * juste se paierait sur la marge de pile de ENF-105.
     * ⚠️ C'est ce membre UNIQUE qui rend la regle mono tache non negociable :
     * `ecrire_trame` l'encode puis bloque 5 a 40 ms dans le pilote SD. Une
     * seconde tache entrant dans le journal pendant ce blocage le reecrirait,
     * et le PIED DE RUN partirait a la carte remplace par un battement. */
    uint8_t tampon_trame_[AIRC_TRAME_MAX];

    /* --- battements differes, mode RAFALE ---------------------------------
     * En RAFALE aucune ecriture SD n'est permise pendant le run (EF-201). Les
     * battements sont donc PRODUITS a 1 Hz — la cadence qu'exige EF-207 — et
     * PERSISTES a la fermeture. Leur horodatage est absolu (uint64 us), donc
     * leur position dans le fichier n'enleve rien a leur exploitation.
     * ⚠️ En RAFALE, EF-207 ne peut de toute facon pas remplir sa mission
     * d'origine (« un log tronque reste exploitable ») : un log tronque en
     * RAFALE est un log vide. La mission qui reste est de dater les compteurs
     * cumules, et elle est tenue. */
    uint8_t  battements_differes_[JOURNAL_BATTEMENTS_DIFFERES_MAX]
                                [JOURNAL_TRAME_BATTEMENT_O];
    uint16_t nb_battements_differes_ = 0;

    StatsJournal  stats_{};
    StatsTampon   stats_tampon_ouverture_{};
};

}  /* namespace airc */

#endif /* AIRC_VEHICULE_JOURNAL_H */
