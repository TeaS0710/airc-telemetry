/* ===========================================================================
 *  AI_RC — FAUSSE CARTE SD, pour banc natif (test_journal_montage.cpp)
 *
 *  ⚠️ CE FICHIER N'EST PAS COMPILE POUR LA CARTE. Il n'est vu que par g++,
 *  quand on compile `journal.cpp` sur un PC. Sur la cible, `#include <SdFat.h>`
 *  designe la vraie bibliotheque (greiman/SdFat 2.3.1, lib_deps).
 *
 *  CE QU'IL DOIT REPRODUIRE, ET POURQUOI CHAQUE DETAIL COMPTE
 *  Le defaut que ce banc doit voir vient d'un comportement PRECIS de SdFat,
 *  lu dans ses sources (version 2.3.1, celle qui est installee) :
 *
 *    SdCard/SdCard.h:75   SdCard* newCard(SdSpiConfig config) {
 *                           m_spiCard.begin(config);
 *                           return &m_spiCard;      <-- INCONDITIONNEL
 *                         }
 *    SdFat.h:103          m_card = m_cardFactory.newCard(spiConfig);
 *    SdFat.h:401          SdCard* m_card = nullptr;
 *    SdFat.h:82           bool begin(SdSpiConfig c) {
 *                           return cardBegin(c) && volumeBegin();
 *                         }
 *    FsLib/FsVolume.h:154 uint8_t fatType() const {
 *                           return m_fVol ? ... : m_xVol ? ... : 0;
 *                         }
 *    FsLib/FsVolume.h:160 freeClusterCount() -> 0 si aucun volume ouvert
 *
 *  Donc, APRES UN begin() RATE :
 *      card()            != nullptr   <-- ⚠️ LE MENSONGE
 *      fatType()         == 0
 *      freeClusterCount()== 0
 *      bytesPerCluster() == 0
 *  et AVANT tout begin() :
 *      card()            == nullptr
 *
 *  Cette fausse carte reproduit exactement ces quatre lignes, et le banc
 *  VERIFIE qu'elle les reproduit avant de s'en servir a quoi que ce soit
 *  d'autre : un faux capteur qui ne ment pas comme l'original ne prouve rien.
 *
 *  Elle compte en outre TOUT acces au support (begin, exists, mkdir, open,
 *  write). C'est ce compteur qui prouve la seconde moitie du correctif : apres
 *  un montage refuse, le journal n'emet RIEN — donc rien sur le bus SPI
 *  partage avec la centrale inertielle.
 * ========================================================================= */

#ifndef AIRC_FAUX_SDFAT_H
#define AIRC_FAUX_SDFAT_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* Drapeaux d'ouverture, memes noms que SdFat. */
#define O_RDONLY 0x00
#define O_WRONLY 0x01
#define O_RDWR   0x02
#define O_CREAT  0x10
#define O_TRUNC  0x20

typedef int SdCsPin_t;
static const uint8_t SHARED_SPI    = 0x01;
static const uint8_t USER_SPI_BEGIN = 0x02;

class FauxSdFs;

/* --- compteurs d'acces au support, partages par toutes les fausses cartes -- */
struct CompteursSupport {
    unsigned nb_begin;
    unsigned nb_exists;
    unsigned nb_mkdir;
    unsigned nb_open;
    unsigned nb_write;
    unsigned nb_free_cluster_count;
};

extern CompteursSupport g_acces_support;

/* ===========================================================================
 *  CAPTURE DU FLUX ECRIT — ajoutee le 6 aout 2026 par le lot J2
 *
 *  ⚠️ POURQUOI : le lot J1 n'avait besoin que de COMPTER les acces (il prouvait
 *  qu'apres un montage rate il n'y en avait AUCUN). Le lot J2 doit prouver ce
 *  qui est ECRIT : que le pied de run est bien la derniere trame du fichier,
 *  qu'il n'y en a qu'un, qu'aucun octet n'est perdu ni double. Compter ne
 *  suffit plus : il faut RELIRE. Les octets sont donc conserves tels quels et
 *  redonnes au decodeur commun (airc_analyseur_alimenter) — le meme que celui
 *  du PC. Un banc qui verifierait le contenu avec son propre decodeur ne
 *  prouverait rien sur le fichier que le PC lira.
 *
 *  ⚠️ RIEN ICI N'EST VU PAR LA CARTE : ce fichier n'est jamais compile pour la
 *  cible. Et rien n'y CHANGE le comportement observe par le lot J1 : les
 *  compteurs `g_acces_support` gardent exactement la meme semantique, et
 *  `test_journal_montage.cpp` compile et passe sans y toucher (59/0).
 *
 *  Variables `inline` (C++17) : elles n'exigent aucune definition dans le
 *  fichier de banc, donc l'ajout ne casse pas le banc de J1.
 * ========================================================================= */

/* Longueur de chaque write() vue par le support, dans l'ordre. C'est elle qui
 * prouve le decoupage en tranches de JOURNAL_SD_TRANCHE_O (512 o) : une
 * ecriture de bloc de 32,5 ko en UNE transaction retiendrait le bus partage
 * avec la centrale inertielle tres au-dela du plafond de 8 ms. */
struct CaptureSd {
    uint8_t* octets;          /* tout ce qui est parti sur la carte */
    size_t   taille;
    size_t   capacite;
    size_t   taille_write_max;  /* la plus grosse transaction observee */
    size_t   nb_write_courtes;  /* transactions < 512 o (fin de bloc) */
    unsigned nb_sync;
};

inline CaptureSd g_capture_sd = {nullptr, 0u, 0u, 0u, 0u, 0u};

/* Hook appele APRES chaque write reellement acceptee. Il sert a deux choses,
 * et a rien d'autre :
 *   - mesurer le temps modelise d'une ecriture SD (chien de garde, defaut D7) ;
 *   - injecter le pire instant possible pour une demande de fermeture (D1). */
using HookEcritureSd = void (*)(size_t taille_acceptee, void* contexte);
inline HookEcritureSd g_hook_ecriture = nullptr;
inline void*          g_hook_contexte = nullptr;

/* Injection d'echec d'ecriture : nombre d'octets encore ACCEPTES par le
 * support. SIZE_MAX = support sain. Sert a prouver qu'une ecriture partielle
 * est comptee et arrete la boucle de tranches au lieu d'etre absorbee. */
inline size_t g_octets_acceptes_restants = (size_t)-1;

inline void capture_sd_reserver(size_t capacite)
{
    if (g_capture_sd.octets != nullptr) { free(g_capture_sd.octets); }
    g_capture_sd.octets   = (uint8_t*)malloc(capacite);
    g_capture_sd.capacite = (g_capture_sd.octets != nullptr) ? capacite : 0u;
    g_capture_sd.taille   = 0u;
}

inline void capture_sd_vider(void)
{
    g_capture_sd.taille           = 0u;
    g_capture_sd.taille_write_max = 0u;
    g_capture_sd.nb_write_courtes = 0u;
    g_capture_sd.nb_sync          = 0u;
}

/* --- fichier --------------------------------------------------------------
 * Le strict necessaire a journal.cpp : ouverture, ecriture, sync, fermeture. */
class FsFile {
public:
    FsFile() = default;
    explicit operator bool() const { return ouvert_; }

    size_t write(const void* donnees, size_t taille)
    {
        if (!ouvert_) { return 0u; }
        ++g_acces_support.nb_write;

        size_t acceptee = taille;
        if (g_octets_acceptes_restants != (size_t)-1) {
            if (acceptee > g_octets_acceptes_restants) {
                acceptee = g_octets_acceptes_restants;
            }
            g_octets_acceptes_restants -= acceptee;
        }

        if (g_capture_sd.octets != nullptr &&
            g_capture_sd.taille + acceptee <= g_capture_sd.capacite) {
            memcpy(g_capture_sd.octets + g_capture_sd.taille, donnees, acceptee);
        }
        g_capture_sd.taille += acceptee;
        if (taille > g_capture_sd.taille_write_max) {
            g_capture_sd.taille_write_max = taille;
        }
        if (taille < 512u) { ++g_capture_sd.nb_write_courtes; }

        octets_ += acceptee;

        /* APRES la capture : une fermeture reentrante declenchee ici doit voir
         * l'etat du fichier tel qu'il est reellement a cet instant. */
        if (g_hook_ecriture != nullptr) {
            g_hook_ecriture(acceptee, g_hook_contexte);
        }
        return acceptee;
    }
    void sync() { ++g_capture_sd.nb_sync; }
    void close() { ouvert_ = false; }

    void ouvrir_de_banc() { ouvert_ = true; octets_ = 0u; }
    uint64_t octets_ecrits() const { return octets_; }

private:
    bool     ouvert_ = false;
    uint64_t octets_ = 0u;
};

/* --- systeme de fichiers -------------------------------------------------- */
class SdFs {
public:
    /* ⚠️ Reproduit `SdBase::begin()` : `cardBegin() && volumeBegin()`.
     * `m_card` est affecte AVANT que le succes soit connu — c'est la ligne qui
     * a produit le faux diagnostic « carte saturee ». */
    bool begin_de_banc()
    {
        ++g_acces_support.nb_begin;
        card_ = &carte_factice_;          /* newCard() rend toujours l'adresse */
        if (!montage_reussira_) {
            fat_type_ = 0;                /* volumeBegin() a echoue */
            return false;
        }
        fat_type_ = 32;                   /* FAT32 */
        return true;
    }

    /* Reglages du banc — ce que la carte physique fera. */
    void regler_montage(bool reussira) { montage_reussira_ = reussira; }
    void regler_espace(uint32_t clusters_libres, uint32_t octets_par_cluster)
    {
        clusters_libres_  = clusters_libres;
        octets_par_cluster_ = octets_par_cluster;
    }

    /* --- API reellement employee par journal.cpp --------------------------- */
    void*    card() { return card_; }
    uint8_t  fatType() const { return fat_type_; }

    uint32_t bytesPerCluster()
    {
        return (fat_type_ != 0) ? octets_par_cluster_ : 0u;
    }
    uint32_t freeClusterCount()
    {
        ++g_acces_support.nb_free_cluster_count;
        /* FsVolume::freeClusterCount() rend 0 quand aucun volume n'est
         * ouvert. C'est ce zero, interprete comme « plus de place », qui
         * annoncait une carte pleine sur une carte absente. */
        return (fat_type_ != 0) ? clusters_libres_ : 0u;
    }
    bool exists(const char* /*chemin*/)
    {
        ++g_acces_support.nb_exists;
        return false;
    }
    bool mkdir(const char* /*chemin*/)
    {
        ++g_acces_support.nb_mkdir;
        return fat_type_ != 0;
    }
    FsFile open(const char* /*chemin*/, int /*drapeaux*/)
    {
        ++g_acces_support.nb_open;
        FsFile f;
        if (fat_type_ != 0) { f.ouvrir_de_banc(); }
        return f;
    }

private:
    int      carte_factice_ = 0;        /* l'objet dont SdFat rend l'adresse */
    void*    card_ = nullptr;           /* SdFat.h:401 — nullptr au depart */
    uint8_t  fat_type_ = 0;
    bool     montage_reussira_ = false;
    uint32_t clusters_libres_ = 0u;
    uint32_t octets_par_cluster_ = 32u * 1024u;
};

#endif /* AIRC_FAUX_SDFAT_H */
